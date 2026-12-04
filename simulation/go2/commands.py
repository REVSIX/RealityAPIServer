"""Named Go2 simulation actions and their joint-space choreography."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Action:
    label: str
    duration: float
    sport_id: int | None = None


ACTIONS = {
    "stand": Action("Stand", 0.8, 1004),
    "balance": Action("Balance stand", 0.8, 1002),
    "crouch": Action("Crouch", 1.8, 1005),
    "sit": Action("Sit", 2.0, 1009),
    "rise": Action("Rise from sit", 0.8, 1010),
    "wave": Action("Wave / Hello", 2.2, 1016),
    "stretch": Action("Stretch", 2.3, 1017),
    "content": Action("Content", 1.8, 1020),
    "dance_1": Action("Dance 1", 3.0, 1022),
    "dance_2": Action("Dance 2", 3.0, 1023),
    "pose": Action("Pose", 1.8, 1028),
    "scrape": Action("Scrape", 2.0, 1029),
    "jump": Action("Forward jump", 2.5, 1031),
    "heart": Action("Heart", 2.4, 1036),
}
ACTION_IDS = {action.sport_id: name for name, action in ACTIONS.items()}
ALIASES = {"hello": "wave", "dance1": "dance_1", "dance2": "dance_2", "stand_up": "stand",
           "stand_down": "crouch", "balance_stand": "balance", "rise_sit": "rise",
           "front_jump": "jump"}


def resolve_action(value):
    if isinstance(value, int) and not isinstance(value, bool):
        name = ACTION_IDS.get(value)
    elif isinstance(value, str):
        name = value.strip().lower().replace(" ", "_").replace("-", "_")
        name = ALIASES.get(name, name)
    else:
        name = None
    if name not in ACTIONS:
        raise ValueError("This sport action is unavailable in the Go2 simulation.")
    return name


def action_targets(name, elapsed, nominal):
    """A bounded physical approximation of each supported sport gesture."""
    portion = max(0., min(1., elapsed / ACTIONS[name].duration))
    envelope = min(1., portion * 4, (1. - portion) * 4)
    envelope = envelope * envelope * (3. - 2. * envelope)
    result = nominal.copy().reshape(4, 3)
    rhythm = math.sin(2. * math.pi * portion * 2)
    if name == "jump":
        if 0.35 <= elapsed < 0.86:
            crouch = min(1., (elapsed - 0.35) / 0.40)
            result[:, 1] += 0.44 * crouch
            result[:, 2] -= 0.84 * crouch
        elif 0.86 <= elapsed < 0.94:
            result[:, 1:] = (0.65, -1.06)
        elif 0.94 <= elapsed < 1.12:
            result[:, 1:] = (0.95, -1.80)
    elif name in ("crouch", "sit", "stretch", "pose"):
        depth = {"crouch": [0.34] * 4, "sit": [0.04, 0.04, 0.47, 0.47],
                 "stretch": [0.28, 0.28, 0.01, 0.01],
                 "pose": [0.16, 0.12, 0.16, 0.12]}[name]
        depth = np.asarray(depth) * envelope
        result[:, 1] += depth
        result[:, 2] -= depth * 1.9
    elif name in ("wave", "scrape", "heart"):
        # Crouch slightly on the supports while the paw lifts. Heart uses a
        # slow curl, whereas Hello swings the paw through two short arcs.
        result[:, 0] += (0.08 if name != "heart" else -0.08) * envelope
        paw = 0 if name != "heart" else 1
        result[paw, 1] += envelope * (0.12 + 0.12 * rhythm)
        result[paw, 2] -= envelope * (0.55 if name == "wave" else 0.38)
        if name == "heart":
            result[paw, 0] -= envelope * (0.12 + 0.05 * rhythm)
            result[0, 0] += 0.04 * envelope
        elif name == "wave":
            result[paw, 0] += 0.19 * envelope * rhythm
    elif name in ("content", "dance_1", "dance_2"):
        result[:, 0] += 0.11 * envelope * rhythm
        depth = 0.09 * envelope * (1. + rhythm)
        legs = [0, 3] if name == "dance_1" else [1, 2]
        result[legs, 1] += depth
        result[legs, 2] -= depth * 2.
    return result.ravel()
