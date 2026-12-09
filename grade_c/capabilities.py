"""Inventory of existing components and missing Grade C functionality."""

CAPABILITIES = (
    ('Line following', 'EXPERIMENTAL', 'XRP sensor-first follower; not yet integrated'),
    ('Basket detection', 'ON-BOARD TESTED', 'Coral detector; reliability needs evaluation'),
    ('Basket pickup', 'UNVERIFIED', 'short reverse and arm test; no measured range or pickup sensing'),
    ('Keyword spotting', 'EXPERIMENTAL', 'combined vision/voice firmware built and flashed; runtime unverified'),
    ('Communication', 'EXPERIMENTAL', 'PC USB relay; no confirmed direct Coral-to-XRP link'),
    ('Pressure plate', 'MISSING', 'detect, approach, wait 3–5 seconds, and return to line'),
    ('Arrow and exit', 'MISSING', 'find overhead arrow, navigate to exit, resume line following'),
    ('Mission coordination', 'MISSING', 'integrate actions, safe stopping, and fault handling'),
)
