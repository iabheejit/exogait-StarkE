#!/usr/bin/env python3
"""
Effort-Based Assist-as-Needed Controller

Implements exponential assistance curve for physiotherapy applications.
EMG measures EFFORT (not position), so we map effort to assistive torque.

Key Insight:
  Same joint angle can have different EMG depending on load, velocity, fatigue.
  Therefore: EMG → Effort → Assistive Torque (NOT EMG → Angle)

Assistance Philosophy (Exponential Curve - Option C):
  - Gentle assistance at low effort (let patient do the work)
  - Aggressive assistance at high effort (support when struggling)
  - Ideal for physiotherapy: encourages active participation while preventing fatigue

Based on Camargo dataset research and EMG-torque relationships.
"""

import numpy as np
import time
from dataclasses import dataclass, field
from typing import Optional, Tuple, List
from enum import Enum
from collections import deque


class FatigueLevel(Enum):
    """Fatigue levels based on median frequency decline"""
    FRESH = 0       # No fatigue detected
    MILD = 1        # 30% MDF decline - add 15% assistance
    MODERATE = 2    # 50% MDF decline - add 30% assistance  
    SEVERE = 3      # 70% MDF decline - add 50% assistance


@dataclass
class AssistanceConfig:
    """Configuration for assistance controller"""
    # Exponential curve parameters
    min_assistance: float = 0.20      # Floor: minimum 20% assistance always
    max_assistance: float = 0.80      # Ceiling: maximum 80% (patient does 20%)
    curve_steepness: float = 3.0      # k in exp(-k * x): higher = steeper ramp
    curve_offset: float = 0.30        # Effort threshold before ramp-up begins
    
    # Effort thresholds (from Camargo dataset research)
    effort_low: float = 0.30          # Below this: minimal effort
    effort_moderate: float = 0.50     # Moderate effort zone
    effort_high: float = 0.70         # High effort - significant assistance
    
    # Physical limits (from Camargo dataset: bicep context)
    max_torque_nm: float = 40.0       # Maximum assistive torque (N·m)
    ramp_rate_nm_s: float = 50.0      # Maximum torque change rate (N·m/s)
    
    # Safety
    emergency_stop_threshold: float = 0.95  # Activation above this = stop
    min_contact_threshold: float = 0.05     # Below this = no contact detected
    
    # Fatigue compensation multipliers
    fatigue_boost: dict = field(default_factory=lambda: {
        FatigueLevel.FRESH: 1.0,
        FatigueLevel.MILD: 1.15,       # +15% assistance
        FatigueLevel.MODERATE: 1.30,   # +30% assistance
        FatigueLevel.SEVERE: 1.50      # +50% assistance
    })


@dataclass
class ControllerState:
    """Real-time state of the assistance controller"""
    timestamp: float = 0.0
    
    # Input signals
    raw_emg: float = 0.0
    envelope: float = 0.0
    activation: float = 0.0           # Normalized 0-1
    
    # Effort estimation
    effort_level: float = 0.0         # Smoothed effort (0-1)
    effort_zone: str = "minimal"      # minimal/low/moderate/high
    
    # Assistance output
    assistance_ratio: float = 0.0     # 0-1 assistance level
    assistive_torque_nm: float = 0.0  # Actual torque command
    servo_command: int = 0            # 0-100 for Arduino
    
    # Fatigue tracking
    fatigue_level: FatigueLevel = FatigueLevel.FRESH
    mdf_baseline: float = 0.0         # Median frequency baseline
    mdf_current: float = 0.0          # Current median frequency
    mdf_decline_pct: float = 0.0      # Percentage decline
    
    # Safety flags
    is_active: bool = False           # Controller engaged
    emergency_stop: bool = False      # E-stop triggered
    ramp_limited: bool = False        # Output was rate-limited


class FatigueDetector:
    """
    Detects muscle fatigue via Median Frequency (MDF) decline.
    
    During sustained contractions, MDF shifts to lower frequencies
    as Type II fibers fatigue and slower Type I fibers compensate.
    """
    
    def __init__(self, sample_rate: float = 500.0, window_size: int = 256):
        self.sample_rate = sample_rate
        self.window_size = window_size
        self.signal_buffer = deque(maxlen=window_size)
        
        # MDF tracking
        self.mdf_baseline = None
        self.mdf_history = deque(maxlen=100)  # Last 100 MDF values
        self.baseline_samples = 50  # Samples to establish baseline
        
    def update(self, raw_signal: float) -> Tuple[FatigueLevel, float]:
        """
        Update fatigue estimate with new EMG sample.
        
        Returns:
            (FatigueLevel, mdf_decline_percentage)
        """
        self.signal_buffer.append(raw_signal)
        
        if len(self.signal_buffer) < self.window_size:
            return FatigueLevel.FRESH, 0.0
        
        # Compute MDF using FFT
        signal = np.array(self.signal_buffer)
        fft = np.abs(np.fft.rfft(signal))
        freqs = np.fft.rfftfreq(len(signal), 1/self.sample_rate)
        
        # Find median frequency
        cumsum = np.cumsum(fft)
        total_power = cumsum[-1]
        if total_power < 1e-6:
            return FatigueLevel.FRESH, 0.0
            
        mdf_idx = np.searchsorted(cumsum, total_power / 2)
        mdf = freqs[min(mdf_idx, len(freqs)-1)]
        
        self.mdf_history.append(mdf)
        
        # Establish baseline
        if self.mdf_baseline is None and len(self.mdf_history) >= self.baseline_samples:
            self.mdf_baseline = np.median(list(self.mdf_history))
        
        if self.mdf_baseline is None or self.mdf_baseline < 1:
            return FatigueLevel.FRESH, 0.0
        
        # Calculate decline
        current_mdf = np.median(list(self.mdf_history)[-10:])  # Recent average
        decline_pct = (self.mdf_baseline - current_mdf) / self.mdf_baseline
        decline_pct = max(0, decline_pct)  # Only positive decline
        
        # Classify fatigue level
        if decline_pct >= 0.70:
            level = FatigueLevel.SEVERE
        elif decline_pct >= 0.50:
            level = FatigueLevel.MODERATE
        elif decline_pct >= 0.30:
            level = FatigueLevel.MILD
        else:
            level = FatigueLevel.FRESH
            
        return level, decline_pct


class ExponentialAssistanceController:
    """
    Main controller implementing effort-based assist-as-needed paradigm.
    
    Assistance Curve (Exponential - Option C):
        assist = max_assist × exp(-k × max(0, threshold - activation))
        
    At low effort: gentle assistance (let patient work)
    At high effort: aggressive assistance (prevent fatigue)
    """
    
    def __init__(self, config: AssistanceConfig = None):
        self.config = config or AssistanceConfig()
        self.state = ControllerState()
        self.fatigue_detector = FatigueDetector()
        
        # Smoothing and rate limiting
        self.prev_torque = 0.0
        self.prev_time = time.time()
        
        # Activation smoothing (electromechanical delay ~50ms)
        self.activation_filter_alpha = 0.15  # ~50ms @ 500Hz
        self.smoothed_activation = 0.0
        
        # Calibration
        self.baseline = 0.0
        self.mvc = 160.0  # Default, will be overwritten
        
    def set_calibration(self, baseline: float, mvc: float):
        """Set calibration values from calibration file"""
        self.baseline = baseline
        self.mvc = mvc
        print(f"Controller calibrated: baseline={baseline:.2f}, MVC={mvc:.2f}")
        
    def compute_activation(self, envelope: float) -> float:
        """
        Convert EMG envelope to normalized activation (0-1).
        
        Applies smoothing to account for electromechanical delay.
        """
        # Normalize
        if self.mvc <= self.baseline:
            return 0.0
            
        raw_activation = (envelope - self.baseline) / (self.mvc - self.baseline)
        raw_activation = np.clip(raw_activation, 0, 1)
        
        # Apply smoothing (low-pass filter for EMD)
        self.smoothed_activation = (
            self.activation_filter_alpha * raw_activation + 
            (1 - self.activation_filter_alpha) * self.smoothed_activation
        )
        
        return self.smoothed_activation
    
    def compute_effort(self, activation: float) -> Tuple[float, str]:
        """
        Determine effort level and zone from activation.
        
        Returns:
            (effort_value, zone_name)
        """
        # Effort is essentially activation, but we can add
        # velocity/acceleration context here if available
        effort = activation
        
        # Classify into zones
        cfg = self.config
        if effort < cfg.min_contact_threshold:
            zone = "no_contact"
        elif effort < cfg.effort_low:
            zone = "minimal"
        elif effort < cfg.effort_moderate:
            zone = "low"
        elif effort < cfg.effort_high:
            zone = "moderate"
        else:
            zone = "high"
            
        return effort, zone
    
    def compute_assistance(self, effort: float, fatigue: FatigueLevel) -> float:
        """
        Compute assistance ratio using exponential curve.
        
        Exponential Curve (Option C - Physiotherapy):
            assist = max × exp(-k × max(0, offset - effort))
            
        This gives:
            - At effort=0: assist ≈ max × exp(-k × offset) ≈ min
            - At effort=offset: assist = max  
            - Smooth exponential ramp between
            
        Actually, we want INCREASING assistance with effort, so:
            assist = min + (max - min) × (1 - exp(-k × max(0, effort - offset)))
        """
        cfg = self.config
        
        # Exponential ramp-up from offset point
        if effort <= cfg.curve_offset:
            # Below threshold: minimum assistance
            base_assist = cfg.min_assistance
        else:
            # Above threshold: exponential ramp to max
            x = effort - cfg.curve_offset
            # 1 - exp(-kx) goes from 0 to ~1 as x increases
            ramp = 1 - np.exp(-cfg.curve_steepness * x)
            base_assist = cfg.min_assistance + (cfg.max_assistance - cfg.min_assistance) * ramp
        
        # Apply fatigue boost
        fatigue_mult = cfg.fatigue_boost.get(fatigue, 1.0)
        boosted_assist = base_assist * fatigue_mult
        
        # Clamp to valid range
        return np.clip(boosted_assist, cfg.min_assistance, 1.0)
    
    def compute_torque(self, assistance_ratio: float, dt: float) -> float:
        """
        Convert assistance ratio to actual torque with rate limiting.
        
        Applies ramp rate limit for safety and smooth control.
        """
        cfg = self.config
        
        # Target torque
        target_torque = assistance_ratio * cfg.max_torque_nm
        
        # Apply ramp rate limit
        max_delta = cfg.ramp_rate_nm_s * dt
        delta = target_torque - self.prev_torque
        
        if abs(delta) > max_delta:
            actual_torque = self.prev_torque + np.sign(delta) * max_delta
            self.state.ramp_limited = True
        else:
            actual_torque = target_torque
            self.state.ramp_limited = False
        
        self.prev_torque = actual_torque
        return actual_torque
    
    def torque_to_servo(self, torque_nm: float) -> int:
        """
        Convert torque to servo command (0-100%).
        
        For now, linear mapping. Could be calibrated to actual motor.
        """
        cfg = self.config
        servo_pct = (torque_nm / cfg.max_torque_nm) * 100
        return int(np.clip(servo_pct, 0, 100))
    
    def update(self, raw_signal: float, envelope: float) -> ControllerState:
        """
        Main update loop - call at sample rate (~500Hz).
        
        Parameters:
            raw_signal: Raw EMG signal (for fatigue detection)
            envelope: Processed EMG envelope from Arduino
            
        Returns:
            Updated ControllerState with all outputs
        """
        now = time.time()
        dt = now - self.prev_time
        self.prev_time = now
        
        # Store inputs
        self.state.timestamp = now
        self.state.raw_emg = raw_signal
        self.state.envelope = envelope
        
        # 1. Compute activation
        self.state.activation = self.compute_activation(envelope)
        
        # 2. Check safety
        if self.state.activation >= self.config.emergency_stop_threshold:
            self.state.emergency_stop = True
            self.state.assistive_torque_nm = 0
            self.state.servo_command = 0
            return self.state
        
        self.state.emergency_stop = False
        
        # 3. Check contact
        if self.state.activation < self.config.min_contact_threshold:
            self.state.is_active = False
            self.state.effort_level = 0
            self.state.effort_zone = "no_contact"
            self.state.assistance_ratio = 0
            self.state.assistive_torque_nm = 0
            self.state.servo_command = 0
            return self.state
        
        self.state.is_active = True
        
        # 4. Detect fatigue (optional - can be disabled for faster response)
        fatigue, decline = self.fatigue_detector.update(raw_signal)
        self.state.fatigue_level = fatigue
        self.state.mdf_decline_pct = decline
        
        # 5. Compute effort
        effort, zone = self.compute_effort(self.state.activation)
        self.state.effort_level = effort
        self.state.effort_zone = zone
        
        # 6. Compute assistance
        self.state.assistance_ratio = self.compute_assistance(effort, fatigue)
        
        # 7. Compute torque with rate limiting
        self.state.assistive_torque_nm = self.compute_torque(
            self.state.assistance_ratio, dt
        )
        
        # 8. Convert to servo command
        self.state.servo_command = self.torque_to_servo(self.state.assistive_torque_nm)
        
        return self.state
    
    def get_curve_visualization(self, n_points: int = 100) -> Tuple[np.ndarray, np.ndarray]:
        """
        Generate assistance curve for visualization.
        
        Returns:
            (effort_values, assistance_values)
        """
        efforts = np.linspace(0, 1, n_points)
        assists = np.array([
            self.compute_assistance(e, FatigueLevel.FRESH) 
            for e in efforts
        ])
        return efforts, assists


# ============ CLI for Testing ============
if __name__ == "__main__":
    import matplotlib.pyplot as plt
    
    # Create controller with default config
    controller = ExponentialAssistanceController()
    controller.set_calibration(0.33, 160.0)
    
    # Visualize the assistance curve
    fig, axes = plt.subplots(2, 2, figsize=(12, 10))
    
    # 1. Assistance curve (main)
    ax = axes[0, 0]
    efforts, assists = controller.get_curve_visualization()
    ax.plot(efforts * 100, assists * 100, 'b-', linewidth=2)
    ax.axhline(y=20, color='g', linestyle='--', label='Min (20%)')
    ax.axhline(y=80, color='r', linestyle='--', label='Max (80%)')
    ax.axvline(x=30, color='orange', linestyle=':', label='Offset (30%)')
    ax.set_xlabel('Effort Level (%)')
    ax.set_ylabel('Assistance Level (%)')
    ax.set_title('Exponential Assistance Curve')
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    
    # 2. Fatigue boost comparison
    ax = axes[0, 1]
    for fatigue in FatigueLevel:
        assists = np.array([
            controller.compute_assistance(e, fatigue) 
            for e in efforts
        ])
        ax.plot(efforts * 100, assists * 100, 
                label=f'{fatigue.name} ({controller.config.fatigue_boost[fatigue]:.0%})')
    ax.set_xlabel('Effort Level (%)')
    ax.set_ylabel('Assistance Level (%)')
    ax.set_title('Fatigue Compensation')
    ax.legend()
    ax.grid(True, alpha=0.3)
    
    # 3. Effort zones
    ax = axes[1, 0]
    cfg = controller.config
    zones = [
        (0, cfg.min_contact_threshold, 'No Contact', 'gray'),
        (cfg.min_contact_threshold, cfg.effort_low, 'Minimal', 'green'),
        (cfg.effort_low, cfg.effort_moderate, 'Low', 'yellow'),
        (cfg.effort_moderate, cfg.effort_high, 'Moderate', 'orange'),
        (cfg.effort_high, 1.0, 'High', 'red')
    ]
    for start, end, label, color in zones:
        ax.axvspan(start * 100, end * 100, alpha=0.3, color=color, label=label)
    ax.set_xlabel('Effort Level (%)')
    ax.set_title('Effort Zones')
    ax.legend(loc='upper left')
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 1)
    
    # 4. Simulated response
    ax = axes[1, 1]
    t = np.linspace(0, 10, 500)
    # Simulate increasing then decreasing effort
    effort_sim = 0.5 * (1 - np.cos(2 * np.pi * t / 10)) * 0.9
    assist_sim = np.array([
        controller.compute_assistance(e, FatigueLevel.FRESH) 
        for e in effort_sim
    ])
    ax.plot(t, effort_sim * 100, 'b-', label='Effort', linewidth=2)
    ax.plot(t, assist_sim * 100, 'r-', label='Assistance', linewidth=2)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Level (%)')
    ax.set_title('Simulated Response')
    ax.legend()
    ax.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig('assistance_curve.png', dpi=150)
    print("Saved assistance_curve.png")
    plt.show()
