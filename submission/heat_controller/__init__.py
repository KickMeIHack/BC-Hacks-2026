"""Heat Robotics autonomous targeting and control policy.

The package is organised as one module per controller stage:

    observation.py   parse + validate one observations.csv row
    pose.py          robot pose estimate (measured or dead-reckoned)
    safety.py        safety supervisor (e-stop, disabled, faults, localization)
    tracking.py      Kalman-filter multi-target tracker with data association
    targeting.py     target selection with priority and hysteresis
    drivetrain.py    body-frame drive planner + limit / boundary shaping
    launcher.py      aim solution, projectile speed, launcher slew limits
    fire_control.py  firing gates, cooldown, ammunition management
    pipeline.py      wires the stages together, one frame at a time

Only the Python standard library is used.
"""

__version__ = "1.0.0"
