"""
Communications and data handling: everything between the ADCS flight software and the people
operating the spacecraft.

    housekeeping.py   which values are sent, how often, at what resolution
    ccsds.py          the packet format: headers, sequence counts, the CRC
    clock.py          the on-board clock and how the ground dates packets
    cdh.py            the on-board computer: sample, record, play back, transmit
    link.py           the radio link budget: which packets arrive intact
    archive.py        the ground: check, find gaps, date, file; the operator's view

The ADCS flight software (fsw/) is unchanged by any of this: it hands its Telemetry message
to the C&DH every step, as it would hand it to a real spacecraft's data bus.
"""
