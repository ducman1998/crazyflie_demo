"""Optional command-rate override shared by the two swarm mission launches."""

import math


def control_rate_override(value):
    """An empty launch argument preserves the parameter file's configured rate."""
    if value == '':
        return {}
    message = f'control_rate_hz must be finite and positive; received {value!r}'
    try:
        rate = float(value)
    except (TypeError, ValueError):
        raise ValueError(message) from None
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError(message)
    return {'control_rate_hz': rate}
