# Autonomous Vehicle Lane Perception Controller

## Overview

The Autonomous Vehicle Lane Perception Controller is a modular, deterministic, and scalable system designed for semantic-driven environments. The architecture enables autonomous navigation through lane tracking, obstacle avoidance, and pedestrian handling, with all behavior defined by naming conventions rather than rigid references.

## Sensor Configuration

### Sensor Roles

The system utilizes three primary sensors with distinct responsibilities:

- **SensorC**: Forward LIDAR scanning exclusively - never participates in lane ray detection
- **SensorL**: Left-side lane detection using angled ray projection
- **SensorR**: Right-side lane detection using angled ray projection

### Key Principle

Lane perception is handled **only** by SensorL and SensorR. SensorC is dedicated to forward obstacle detection.

## Semantic Object Classification

### Classification System

Object understanding is entirely semantic and derived from configurable name prefixes. The system checks object names up a limited ancestor chain for classification.

### SEMANTICS Table

The editable SEMANTICS table defines name prefixes for object classification:

| Class | Purpose | Detection Method |
|-------|---------|-----------------|
| Road | Road surfaces | Ignored in LIDAR sweeps |
| Lane | Lane markings | Ignored in LIDAR sweeps |
| MiscLane | Auxiliary lane features | Context-dependent |
| Vehicle | Dynamic vehicles | Lead threat evaluation |
| Pedestrian | Pedestrian actors | Special handling with yield behavior |
| Barrier | Static obstacles | Steering influence |
| Avoid | Tagged obstacles | Bias steering triggers |
| Unknown | Unclassified objects | Default obstacle handling |

**Important**: No hardcoded object references are required. All classification is prefix-based.

## Core Perception Tasks

The controller performs three core perception tasks:

1. **Lane Tracking**: Maintains vehicle position within lane boundaries
2. **Obstacle Avoidance**: Navigates around detected obstacles
3. **Pedestrian Handling**: Conservative response to pedestrian presence

## Lane Detection System

### Ray-Based Detection

Lane detection uses multiple short angled rays projected from left and right sensors:

- Short rolling history per ray to suppress flicker and false positives
- Dual detection methods:
  - Primary: Semantic classification
  - Fallback: Color detection

### Steering Correction Algorithm

Steering correction is computed from two blended components:

1. **Ray Count Imbalance**: Difference between left and right sensor ray detections
2. **Forward Distance Error**: Deviation from adaptive ideal lane width

### Stability Layers

Multiple stability mechanisms prevent oscillation:

- Smoothing filters for gradual corrections
- Sign flip damping to prevent rapid direction changes
- Deadzones for small errors
- Oversteer subtraction for oscillation prevention

## LIDAR System (SensorC)

### Sweep Configuration

SensorC performs a wide-angle LIDAR sweep with configurable parameters:

```python
# Example LIDAR Configuration
LIDAR_CONFIG = {
    'beam_count': 32,          # Number of rays in sweep
    'spread_angle': 120,       # Degrees of coverage
    'max_distance': 50.0,      # Maximum detection range
    'skip_semantics': ['Road', 'Lane']  # Ignored classes
}
```

### Iterative Raycasting

Each beam uses iterative raycasting that:
- Skips ignorable semantic classes (Road, Lane surfaces)
- Only considers meaningful obstacles for steering influence
- Checks name prefixes up ancestor chain for classification

### Extracted Signals

The LIDAR module extracts multiple signals for decision-making:

- **Nearest Lead Dynamic Actor**: Forward threat evaluation
- **Avoid Tagged Obstacles**: Objects requiring bias steering
- **Pedestrian Detections**: Specific pedestrian locations
- **Occupancy Counts**: Left, right, and center zone occupation
- **Longest Free Steering Sector**: Optimal clearance direction

## Obstacle Avoidance State Machine

### State Modes

The obstacle avoidance system operates as a session-based state machine:

```
┌─────────┐
│ Cruise  │ ──────> Normal driving state
└────┬────┘
     │
     │ Obstacle detected
     ▼
┌──────────────┐
│ Soft Avoid   │ ──────> Minor steering adjustment
└──────┬───────┘
       │
       │ Distance/density threshold exceeded
       ▼
┌──────────────────┐
│ Emergency Avoid  │ ──────> Aggressive avoidance maneuver
└────────┬─────────┘
         │
         │ Past obstacle
         ▼
┌─────────┐
│ Clearing│ ──────> Confirming clearance
└────┬────┘
     │
     │ Sustained clearance confirmed
     ▼
┌─────────┐
│ Rejoin  │ ──────> Return to lane center
└─────────┘
```

### State Transition Logic

- **Steering Bias Latching**: Once a side is chosen, the bias is latched to prevent rapid flipping mid-maneuver
- **Emergency Escalation Triggers**:
  - Distance thresholds exceeded
  - High hit density
  - Center alignment conflict
- **Rejoin Requirements**: Sustained clearance confirmation before returning to cruise

## Pedestrian Handling

### Movement Estimation

The system estimates pedestrian motion using:

- **Distance Change Rate**: Velocity estimation over time
- **Angular Change Rate**: Direction change detection

### Conservative Behavior

Pedestrian handling prioritizes safety:

1. **Moving Pedestrians**:
   - Trigger deceleration behavior when inside yield radius
   - Maintain safe following distance

2. **Stationary Pedestrians**:
   - Monitor duration of stationary state
   - After threshold, transition to controlled avoidance
   - Use sector selection strategy:
     - Bias toward low angle deviation
     - Prefer higher clearance sectors

## Steering Fusion

### Dynamic Weight Adjustment

Lane steering and obstacle steering are dynamically fused based on obstacle proximity:

```python
# Simplified fusion algorithm
def compute_steering(lane_steering, obstacle_steering, obstacle_distance):
    # As obstacles approach, lane influence decreases
    lane_weight = min(1.0, obstacle_distance / FUSION_DISTANCE)
    obstacle_weight = 1.0 - lane_weight
    
    return (lane_steering * lane_weight + 
            obstacle_steering * obstacle_weight)
```

### Fusion Behavior

- **Obstacles Approaching**: Lane influence weight decreases
- **Clear Path**: Lane centering regains dominance
- **Purpose**: Prevents conflict between corridor maintenance and collision avoidance

## Speed Control

### Acceleration Limits

Speed control uses smooth acceleration and deceleration limits:

- Maximum acceleration rate
- Maximum deceleration rate
- Jerk limiting for passenger comfort

### Dynamic Speed Multipliers

Additional multipliers reduce speed during:

- **Strong Steering Input**: Reduce speed during tight turns
- **Avoidance Sessions**: Lower speed during obstacle maneuvers
- **Pedestrian Events**: Conservative speed near pedestrians
- **Post-Avoid Recovery**: Gradual speed increase after avoidance

## Heading Control

### Stabilization Mechanisms

Heading hold and recenter logic stabilize orientation:

- **Heading Hold**: Maintains desired heading after corrections
- **Recenter Logic**: Gradually returns to lane center after avoidance maneuvers
- **Damping**: Prevents overshoot during recenter

## Configuration Architecture

### Centralized CONFIG

All tuning constants are centralized in a CONFIG structure:

```python
CONFIG = {
    # Lane Detection
    'lane_ray_count': 5,
    'lane_ray_angle': 30,
    'lane_history_size': 5,
    'lane_ideal_width': 3.5,
    
    # LIDAR
    'lidar_beam_count': 32,
    'lidar_spread_angle': 120,
    'lidar_max_range': 50.0,
    
    # Obstacle Avoidance
    'soft_avoid_distance': 10.0,
    'emergency_distance': 5.0,
    'clearing_duration': 2.0,
    
    # Pedestrian
    'pedestrian_yield_radius': 8.0,
    'stationary_threshold': 3.0,
    
    # Speed Control
    'max_acceleration': 2.0,
    'max_deceleration': 3.5,
    'steering_speed_reduction': 0.7,
    
    # Steering
    'steering_smooth_factor': 0.3,
    'deadzone_threshold': 0.05,
}
```

### Benefits

- **Rapid Adjustment**: Tune parameters without structural rewrites
- **Maintainability**: Single source of truth for all constants
- **Testing**: Easy parameter variation for testing
- **Documentation**: Self-documenting configuration values

## System Architecture Benefits

### Modularity

- Clear separation of concerns between sensors and subsystems
- Independent testing of components
- Easy addition of new sensors or capabilities

### Determinism

- Predictable behavior from configuration
- Reproducible results for testing
- State machine clarity

### Scalability

- Semantic-driven approach scales to new object types
- No code changes for new obstacle classes
- Configuration-based tuning for different environments

## Implementation Checklist

- [x] Define sensor responsibilities (SensorC, SensorL, SensorR)
- [x] Implement SEMANTICS table for object classification
- [x] Create lane detection ray system with history
- [x] Build LIDAR sweep with iterative raycasting
- [x] Implement obstacle avoidance state machine
- [x] Add pedestrian movement estimation and handling
- [x] Develop steering fusion algorithm
- [x] Create speed control with dynamic multipliers
- [x] Add heading hold and recenter mechanisms
- [x] Centralize all tuning constants in CONFIG

## Future Enhancements

- [ ] Add machine learning-based semantic classification
- [ ] Implement predictive obstacle trajectory modeling
- [ ] Enhance pedestrian intent recognition
- [ ] Add multi-vehicle coordination capabilities
- [ ] Develop weather-adaptive perception tuning
