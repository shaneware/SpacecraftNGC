"""
Education topics for Phase 6 step 1: telemetry as operators receive it.  Packets, resolution,
the data budget, the link budget, time correlation, and reading telemetry.  Same shape as
content.TOPICS (merged into it there).

Numbers are RefSat-6's defaults: comms/ and analysis/data_budget.py.
"""

TELEMETRY_TOPICS = {
    "telemetry_packets": {
        "title": "Telemetry Packets: What Reaches the Ground",
        "icon": "📦",
        "sections": [
            {
                "heading": "Operators never see the flight software",
                "body": (
                    "Everything an operator knows about the spacecraft arrived as packets: a few "
                    "hundred bytes at a time, during the minutes a station can see it.  The flight "
                    "software knows hundreds of values every step; the ground gets the ones someone "
                    "chose to send, at the rate someone chose, at the resolution someone chose.\n\n"
                    "So telemetry is part of the design.  If the value you need to diagnose a fault "
                    "is not in a packet, the fault cannot be diagnosed.  A GNC engineer is asked "
                    "\"what do you need to see on the ground?\" early in a project.  The answer "
                    "becomes the telemetry list.\n\n"
                    "In this simulator the operator (ops/) works only from the ground archive "
                    "(comms/archive.py): the latest real-time status, and the events received.  It "
                    "is never handed the flight software's state directly."
                ),
                "key_points": [
                    "The ground knows only what is in a packet.",
                    "The telemetry list is a design product: ask what diagnosis needs.",
                    "This simulator's operator reads the archive, not the flight software.",
                ],
            },
            {
                "heading": "The CCSDS Space Packet",
                "body": (
                    "Almost every spacecraft uses the CCSDS Space Packet (CCSDS 133.0-B-2):\n\n"
                    "  6-byte primary header\n"
                    "     version (3 bits), type (1: telemetry or command), secondary-header flag\n"
                    "     APID (11 bits): which packet this is; the ground decodes by APID alone\n"
                    "     sequence flags (2), sequence count (14 bits): +1 per packet, per APID\n"
                    "     data length (16 bits): bytes after the header, minus 1\n"
                    "  secondary header: here a 6-byte time code (4 bytes of seconds, 2 of 1/65536 s)\n"
                    "  data: the values\n"
                    "  2-byte CRC (packet error control)\n\n"
                    "A recorded power packet from this simulator, byte by byte:\n\n"
                    "  0C 20 C0 29 00 0F | 00 00 04 D2 80 00 | BB 21 04 E2 03 CF 00 05 | C7 30\n\n"
                    "  0C 20   0000 1100 0010 0000: version 0, telemetry, time code follows,\n"
                    "          APID 0x420 = EPS (0x20) with bit 10 set: the recorded copy\n"
                    "  C0 29   unsegmented packet, sequence count 41\n"
                    "  00 0F   15: 16 bytes follow (6 time + 8 data + 2 CRC)\n"
                    "  00 00 04 D2 80 00   on-board time 1234 + 0x8000/65536 = 1234.5 s\n"
                    "  BB 21   47905 × (1/65534) = 0.731 state of charge\n"
                    "  04 E2   1250 × 0.01 W = 12.50 W from the array\n"
                    "  03 CF   975 × 0.01 W = 9.75 W of load\n"
                    "  00      transmitter off: recorded out of contact\n"
                    "  05      0000 0101: wheels 1 and 3 switched on, wheel 2 off\n"
                    "  C7 30   CRC-16-CCITT of everything before it\n\n"
                    "All CCSDS fields are big-endian (network byte order), whatever byte order the "
                    "flight processor uses."
                ),
                "key_points": [
                    "APID: what the packet is.  Sequence count: whether any were lost.  Length: where the next starts.",
                    "The time code dates the data on board, not on arrival.",
                    "Big-endian on the wire, always.",
                ],
            },
            {
                "heading": "Sequence counts and the CRC",
                "body": (
                    "The sequence count is how the ground finds lost packets.  On one APID, a jump "
                    "from 41 to 44 means 42 and 43 are missing.  The count has 14 bits and wraps "
                    "after 16,383 to 0, so the gap is (new − old − 1) mod 16384.  At one packet a "
                    "second it wraps every 4.5 hours.\n\n"
                    "Each packet ends in a CRC-16 (polynomial x¹⁶ + x¹² + x⁵ + 1): the remainder of "
                    "the packet, read as a polynomial over bits, divided by that polynomial.  It "
                    "catches every error of 1 to 3 bits and every burst of up to 16 bits.  A packet "
                    "that fails it is dropped, not decoded: a wrong number in the archive is worse "
                    "than a gap, because a gap is visible and a wrong number is not.\n\n"
                    "Real-time and recorded copies of a packet have different APIDs (here bit 10 "
                    "set for recorded).  Each stream keeps its own count, so the ground can find "
                    "gaps in each.  If both shared one count, a recorded packet taken every tenth "
                    "second would look like nine lost packets."
                ),
                "key_points": [
                    "Gap = (new − old − 1) mod 16384, per APID.",
                    "A failed CRC means drop the packet: a visible gap beats an invisible error.",
                    "Separate APIDs for real-time and recorded streams keep gap detection honest.",
                ],
            },
        ],
    },

    "telemetry_resolution": {
        "title": "Telemetry Resolution: Choosing Each Field's LSB",
        "icon": "📏",
        "sections": [
            {
                "heading": "Counts and the least significant bit",
                "body": (
                    "Most telemetry fields are integers.  The engineering value is counts × LSB, so "
                    "the LSB is the resolution and the integer's size sets the range:\n\n"
                    "  wheel momentum    int16, LSB 0.002 mN·m·s   range ±65.5 mN·m·s (capacity 50)\n"
                    "  magnetic field    int16, LSB 2 nT           range ±65.5 µT (≤ 50 µT at 500 km)\n"
                    "  state of charge   uint16, LSB 1/65534       resolution 0.0015%\n"
                    "  pointing error    uint16, LSB 0.003°        range 196°\n\n"
                    "The rule: the LSB well below the smallest change anyone will trend, and the "
                    "range above the largest value the unit can report.  Halving the LSB of an "
                    "int16 halves its range: resolution and range are traded inside a fixed number "
                    "of bits.\n\n"
                    "Quantization is an error like any other.  It is uniform over ±LSB/2, so its "
                    "standard deviation is LSB/√12.  For the magnetometer that is 0.58 nT, small "
                    "against the 61 nT residual after calibration (ADCS-011)."
                ),
                "key_points": [
                    "Value = counts × LSB; the LSB is the resolution.",
                    "Fixed bits: finer LSB means smaller range.",
                    "Quantization error σ = LSB / √12.",
                ],
            },
            {
                "heading": "When an integer is the wrong choice",
                "body": (
                    "A quaternion component lies in [−1, 1].  As int16 its LSB would be 1/32767, and "
                    "the smallest angle change it could show is about 2/32767 rad = 0.0035°.  The "
                    "relative pointing requirement is 0.01° (ADCS-004), and the measured RPE is "
                    "0.0071°.  Trending pointing stability from int16 quaternions would show "
                    "steps of half the effect you are looking for.\n\n"
                    "So attitude, rates and the estimator's numbers go as float32: 24 bits of "
                    "mantissa, a resolution of about 6e-8 of the value.  The cost is bytes: four "
                    "float32 components are 16 bytes against 8.  Every field is that trade: what the "
                    "analysis needs against what the link can carry."
                ),
                "key_points": [
                    "Check the LSB against the requirement the data will verify.",
                    "int16 quaternions resolve 0.0035°: too coarse for a 0.01° stability requirement.",
                    "float32 doubles the bytes; spend them where resolution matters.",
                ],
            },
            {
                "heading": "No value, and saturation",
                "body": (
                    "A sensor reading marked invalid must not be sent as 0: zero is a value.  One "
                    "code per field type is reserved for \"no value\": here the most negative count "
                    "for signed fields (−32768 for int16) and the largest for unsigned.  The ground "
                    "decodes it as NaN, and plots show a gap.\n\n"
                    "A value outside the range is sent as the largest count.  It saturates.  The "
                    "ground sees a flat top and must know the true value may be larger.  A "
                    "magnetometer pinned at its range and a telemetry field pinned at its range look "
                    "the same: the first is a sensor problem, the second a telemetry-design problem."
                ),
                "key_points": [
                    "Reserve a code for \"no value\"; never use 0.",
                    "A flat top at the range limit hides the true value.",
                    "Know each field's range before reading a plateau as physics.",
                ],
            },
        ],
    },

    "data_budget": {
        "title": "Data Budget: Store and Forward",
        "icon": "⇅",
        "sections": [
            {
                "heading": "Two streams",
                "body": (
                    "A low-Earth-orbit spacecraft sees a ground station for about 10 minutes at a "
                    "time, a few times a day.  Housekeeping therefore travels two ways:\n\n"
                    "  real time   sent as it is made, while a station is in view: every 1 s here\n"
                    "  recorded    written to on-board memory all the time: every 10 s here,\n"
                    "              played back during contacts, oldest first\n\n"
                    "RefSat-6's rates (comms/cdh.py):\n\n"
                    "  one set of 8 housekeeping packets   360 bytes with headers\n"
                    "  recorded, every 10 s                36 B/s, 2.9 MiB a day\n"
                    "  real time, every 1 s                360 B/s\n"
                    "  link: 9,600 bit/s × 0.85 framing    1,020 B/s\n"
                    "  left for playback                   660 B/s\n\n"
                    "The recording rate sets what you can see between contacts.  A 3-second "
                    "transient between two 10-second samples is invisible in playback.  Events "
                    "(mode changes, faults, command results) are therefore recorded the moment they "
                    "happen, and missions carry high-rate diagnostic recordings that the ground can "
                    "switch on."
                ),
                "key_points": [
                    "Real time in contact; recorded always, played back later.",
                    "The recorded rate sets what is visible out of contact.",
                    "Events are recorded when they happen, whatever the rate.",
                ],
            },
            {
                "heading": "The recorder is a queue",
                "body": (
                    "The recorder fills at the recorded rate and drains during playback.  Two "
                    "questions size it (analysis/data_budget.py, over two days of contacts):\n\n"
                    "  Does a day's playback exceed a day's recording?\n"
                    "     4.0 MiB of playback against 2.9 MiB recorded: 1.4×.  If it were below 1×, the\n"
                    "     backlog would grow without limit, however large the recorder.\n"
                    "  What is the largest backlog?\n"
                    "     769 KiB.  The recorder (2 MiB) holds 2.7× that (CDH-001).\n\n"
                    "The obvious estimate, data recorded over the longest gap between contacts "
                    "(3.0 h, 374 KiB), is half the real backlog.  Some passes are too low or too "
                    "short to play anything back (playback starts at 10° elevation), so data pile up "
                    "across several gaps.  Running the queue finds this; the formula does not.\n\n"
                    "The same queue gives each byte's wait: recorded at time t, it reaches the ground "
                    "when the total played back passes the total recorded by t.  The worst wait is "
                    "6.1 hours, inside MIS-006's 24.  The Data Budget analysis draws all of this, and "
                    "the flown recorder on the Telemetry page follows the prediction to within a "
                    "few KiB (tests/test_telemetry.py)."
                ),
                "key_points": [
                    "Daily playback must exceed daily recording, or the backlog grows forever.",
                    "Size the recorder on the largest backlog, not on the longest gap.",
                    "Wait = when the played-back total reaches the total recorded by then.",
                ],
            },
        ],
    },

    "link_budget": {
        "title": "Link Budget: Will the Packet Arrive?",
        "icon": "📡",
        "sections": [
            {
                "heading": "Adding gains and losses",
                "body": (
                    "A link budget adds gains and losses in decibels to find the energy per bit "
                    "over the noise density at the receiver, Eb/N0:\n\n"
                    "  Eb/N0 = P_tx + G_sc − L_fs − L_other + G/T − 10·log10(k) − 10·log10(R_bit)\n\n"
                    "RefSat-6's UHF downlink (comms/link.py), dB:\n\n"
                    "                        overhead (500 km)   10° elevation (1,695 km)\n"
                    "  transmit power, 1 W        0.0                 0.0\n"
                    "  spacecraft antenna        +2.0                +0.5   (station 66° off its axis)\n"
                    "  free-space loss         −139.2              −149.8\n"
                    "  other losses              −6.0                −6.0\n"
                    "  ground G/T               −16.0               −16.0\n"
                    "  −10·log10(k)            +228.6              +228.6\n"
                    "  data rate, 9,600 bit/s   −39.8               −39.8\n"
                    "  Eb/N0                     29.5                17.4\n"
                    "  required (BER 1e-5)       11.6                11.6\n"
                    "  margin                    18.0                 5.8\n\n"
                    "Free-space loss is 20·log10(4πd/λ): 3.4 times the range is 10.6 dB.  That "
                    "is why every pass starts and ends weak."
                ),
                "key_points": [
                    "Work in decibels: gains add, losses subtract.",
                    "Free-space loss grows 6 dB per doubling of range.",
                    "Margin = Eb/N0 achieved − Eb/N0 required.",
                ],
            },
            {
                "heading": "From margin to lost packets",
                "body": (
                    "For coherent BPSK the bit error rate is BER = ½·erfc(√(Eb/N0)); a real modem "
                    "needs a couple of dB more (its implementation loss).  A packet of n bits "
                    "arrives intact with probability (1 − BER)ⁿ.  For a 60-byte packet:\n\n"
                    "  margin +3 dB    4 in 10 million lost\n"
                    "  margin  0 dB    1 in 200\n"
                    "  margin −3 dB    1 in 2\n\n"
                    "Six decibels separate a clean link from a useless one.  Designers ask for 3 dB "
                    "of margin (CDH-002: 5.8 dB at 10°) to cover what the budget leaves out: fades, "
                    "interference, errors in the antenna pattern.  Real UHF links also lose packets "
                    "to interference at any margin; the model loses 0.2% at random for that."
                ),
                "key_points": [
                    "BER falls steeply with Eb/N0; packet loss follows (1 − BER)ⁿ.",
                    "3 dB of margin: almost no loss.  −3 dB: half the packets lost.",
                    "Some loss is not thermal: interference and fades.",
                ],
            },
            {
                "heading": "Attitude affects the link",
                "body": (
                    "The antenna is on one face of the bus, here the nadir face with the imager. "
                    "Its gain falls with the angle to the station: the model is a cardioid, "
                    "(1 + cos θ)/2, with a floor 15 dB down where the bus blocks the signal.\n\n"
                    "Pointing at nadir, the station is at most 67° off the antenna axis, and the "
                    "margin above 10° is at least 5.8 dB.  In a sun-safe spin the nadir face turns "
                    "toward space once a revolution.  With the station behind the bus, the margin "
                    "at 10° elevation is −7.7 dB, and packets drop out in step with the spin.  An "
                    "operator who sees periodic dropouts during commissioning should look at the "
                    "attitude before the radio.\n\n"
                    "This is one reason spacecraft carry two antennas on opposite faces, and why a "
                    "safe mode is designed with the communications geometry in mind."
                ),
                "key_points": [
                    "Antenna gain depends on the angle to the station: attitude matters.",
                    "Sun-safe spin: periodic dropouts in step with the spin.",
                    "Safe modes must keep the link; two antennas give full coverage.",
                ],
            },
        ],
    },

    "time_correlation": {
        "title": "Time Correlation: Dating the Packets",
        "icon": "⏱",
        "sections": [
            {
                "heading": "The on-board clock drifts",
                "body": (
                    "Without GNSS, a spacecraft counts seconds from boot with a crystal oscillator. "
                    "Crystals run fast or slow by parts per million, and the rate changes with "
                    "temperature and age.  RefSat-6's runs 20 ppm fast: 1.7 seconds a day.\n\n"
                    "Every packet carries on-board time (OBT).  To turn OBT into UTC the ground "
                    "collects pairs from real-time packets:\n\n"
                    "  transmit time = receive time − range / c − known delay on board\n\n"
                    "and fits a straight line, UTC = a + b·OBT.  Recorded packets, played back hours "
                    "later, are dated with the same line.  Their own arrival time says nothing about "
                    "when they were made."
                ),
                "key_points": [
                    "OBT drifts: 20 ppm is 1.7 s a day.",
                    "Pairs come from real-time packets: receive time minus light time.",
                    "Recorded packets are dated by the fitted line, not by arrival.",
                ],
            },
            {
                "heading": "Residual against dating error",
                "body": (
                    "Each pair is off by the random delay between time-stamping and transmission: "
                    "11.5 ms (1σ) here.  The fitted line averages thousands of pairs, so it is far "
                    "better than any one pair.  Over the 4-hour operations run (CDH-003), 12,768 "
                    "pairs fixed the drift at 19.97 ppm, and every packet was dated within 0.28 ms "
                    "(3σ).\n\n"
                    "How well the slope (the drift) is known depends on the time spanned:\n\n"
                    "  σ_slope = σ_pair / (√n · spread of OBT)\n\n"
                    "One 7-minute pass: 0.0115 / (√420 × 121 s) ≈ 4.6 ppm.  Passes hours apart: a "
                    "small fraction of a ppm.  A single pass dates its own packets well and "
                    "extrapolates badly; correlation improves pass by pass.\n\n"
                    "A GNSS receiver disciplines the clock and removes most of this work.  Locked "
                    "to the receiver's pulse per second, RefSat-6's on-board time stays within "
                    "29 ns (3σ, CDH-004): ten thousand times closer than correlation.  The Learn "
                    "topic 'GNSS Time' shows how, and what happens when the fix is lost."
                ),
                "key_points": [
                    "The fitted line is much better than any single pair.",
                    "The drift is learned from a long time span, not from many points in one pass.",
                    "GNSS time removes the need for most correlation.",
                ],
            },
        ],
    },

    "reading_telemetry": {
        "title": "Reading Telemetry Like an Operator",
        "icon": "🔭",
        "sections": [
            {
                "heading": "Now, and the record",
                "body": (
                    "The ground holds two views of the spacecraft (comms/archive.py):\n\n"
                    "  the current state   only from real-time packets\n"
                    "  the record          every packet, real time and playback, in time order\n\n"
                    "A playback packet that arrives now may describe the spacecraft hours ago.  If "
                    "the newest-arrived packet set \"now\", a playback of last night's sun-safe would "
                    "show a spacecraft in sun-safe that is actually imaging.\n\n"
                    "The same care applies to any value from an earlier contact.  This simulator's "
                    "operator decides commissioning on the state of charge, and counts a power "
                    "reading only if it arrived in the current pass.  An old reading would let it "
                    "commission on a charge the battery no longer has."
                ),
                "key_points": [
                    "\"Now\" comes only from real-time packets.",
                    "A value from the last pass is history, not state.",
                    "Know the age of every number you act on.",
                ],
            },
            {
                "heading": "Gaps, zeros and acknowledgements",
                "body": (
                    "Habits that keep operators out of trouble:\n\n"
                    "  • A gap is not a zero.  Missing packets show as gaps; never fill them in.\n"
                    "  • A flat line at a round number may be a saturated field or a stale value.\n"
                    "  • One packet is not a trend.  Wait for the next before acting, unless the\n"
                    "    procedure says act now.\n"
                    "  • Contact begins at telemetry lock (AOS: acquisition of signal), not when the\n"
                    "    station rises.  Here the operator waits for the first real-time status.\n"
                    "  • A command sent is not a command executed.  The ground knows it ran when the\n"
                    "    acknowledgement event arrives: at once in contact, or in playback for a\n"
                    "    time-tagged command that ran between passes.\n\n"
                    "Events carry an on-board counter, so the same event arriving in real time and "
                    "again in playback is filed once.  The Telemetry page shows any field of the "
                    "archive, real time as dots and playback as crosses."
                ),
                "key_points": [
                    "Gaps stay gaps.",
                    "AOS means telemetry lock.",
                    "Executed is known only from the acknowledgement.",
                ],
            },
        ],
    },
}
