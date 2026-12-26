"""
Hover-to-learn: a short hint for every control, chart, page and 3D object, and where its full
lesson is.  The page marks an element with `data-learn="<key>"`; the browser shows the hint
after a dwell, and "Learn more" opens the topic at `section` (a heading's first words).

Configuration fields declared with `params.param` get hints automatically: their label and
hint text, and the topic of the class that owns them.  `hint(key)` resolves both kinds.
A test checks that every key the GUI renders resolves to a hint.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Hint:
    title: str
    text: str
    topic: str = ''            # an education.content.TOPICS key ('' = no lesson)
    section: str = ''          # the start of a section heading in that topic


H = Hint
HINTS: dict[str, Hint] = {
    # --- the shell ------------------------------------------------------------------------
    'shell.run': H('Run', 'Runs the analysis on the button with everything you have configured. The run happens in '
                   'its own process, so the page stays live; Stop really stops it.  Shortcut: Ctrl+Enter.',
                   'simulation_fidelity'),
    'shell.analysis_menu': H('Other analyses', 'Monte Carlo, linear analysis, pointing budget, sizing, gain design, '
                             'data budget, anomaly drills and lifetime: each takes the same configuration and answers '
                             'a different design question.', 'campaigns'),
    'shell.stop': H('Stop', 'Ends the run now, including every process a campaign started.'),
    'shell.progress': H('Progress', 'How far the run has got and an estimate of the time left, from the rate so far.'),
    'shell.scenario': H('Scenario', 'A named starting point: the spacecraft, orbit, control law, faults and duration for '
                        'one lesson or requirement case, set in one click.  Edit anything afterwards.',
                        'mission_requirements'),
    'shell.undo': H('Undo', 'Takes back the last configuration change (Ctrl+Z).  Redo: Ctrl+Y.'),
    'shell.redo': H('Redo', 'Puts back the change you undid (Ctrl+Y).'),
    'shell.tour': H('Guided tours', 'Three operational stories that walk through every feature: detumbling after '
                    'separation, flying an imaging pass, and working a wheel failure.'),
    'shell.learn': H('Learn', 'The full lessons: 58 topics with worked examples and quizzes.  Every control and chart '
                     'also explains itself if you rest the pointer on it.  Shortcut: L.'),
    'shell.theme': H('Theme', 'Dark (mission control) or light.  Each theme has its own colours, chosen to stay '
                     'distinguishable for colour-blind readers.'),
    'shell.palette': H('Command palette', 'Ctrl+K: type to find any scenario, analysis, page, lesson or tour.'),
    'shell.home': H('Home', 'The overview: the tours, the requirements and what has been verified.'),
    'shell.settings': H('Settings', 'How long to rest on an item before its hint appears, and other preferences.'),
    'shell.cpp_badge': H('Flight software target', 'Where the flight software runs: Python in this process, Python '
                         'through the byte-level message format, or the C++ flight software as a separate process '
                         '(WSL on Windows).  The same messages cross the same interface in all three.',
                         'flight_software_interface', 'Software-'),

    # --- the rail panels --------------------------------------------------------------------
    'panel.bus': H('Bus and mass properties', 'Size, mass and inertia of the spacecraft, where its centre of mass sits '
                   'and its residual magnetism.  These set how hard it is to turn and how strongly the environment '
                   'pushes it.', 'attitude_dynamics'),
    'panel.actuators': H('Actuators', 'Magnetorquer rods push against the Earth\'s field; reaction wheels trade '
                         'momentum with the body.  Rods are cheap and never saturate but can\'t torque along the '
                         'field; wheels are precise but fill up.', 'reaction_wheels'),
    'panel.sensors': H('Sensors', 'Each sensor is modelled from a real datasheet: noise, bias, sample rate, field of '
                       'view and keep-out zones.  What the sensors can see decides what the flight software can know.',
                       'state_estimation'),
    'panel.control': H('Control', 'The control law that turns knowledge into torque, the estimator that turns sensor '
                       'readings into knowledge, and where the flight software runs.', 'pd_control'),
    'panel.orbit': H('Orbit and fidelity', 'Where the spacecraft flies, when, for how long, and how faithfully the '
                     'environment is modelled.', 'orbital_mechanics'),
    'panel.navigation': H('Onboard navigation', 'How the flight software knows its own orbit: a GNSS receiver and a '
                          'Kalman filter that propagates between fixes.', 'onboard_navigation'),
    'panel.mission': H('Mission operations', 'Turn on the mode manager and a ground team: the flight software picks '
                       'its modes, FDIR guards the units, and operators command it during station passes.',
                       'operations'),
    'panel.faults': H('Faults', 'Inject a failure at a chosen time and watch fault detection, isolation and recovery '
                      'respond, or not: some faults trip nothing and show only in the trends.', 'fdir'),
    'panel.analyses': H('Analysis settings', 'Parameters for each analysis: how many Monte Carlo runs, which strip to '
                        'budget, how many days of contacts.', 'campaigns'),

    # --- controls inside the panels ---------------------------------------------------------
    'bus.preset': H('Bus preset', 'A 3U, 6U or 12U CubeSat, or a 150 kg ESPA-class microsat.  Inertia grows with the '
                    'square of size, so the same actuators do very different jobs.', 'attitude_dynamics'),
    'bus.dimensions': H('Dimensions and mass', 'The body is a uniform box; its inertia follows from these.  Larger '
                        'inertia: slower to disturb, slower to control.', 'attitude_dynamics', "Euler"),
    'bus.inertia': H('Inertia', 'Principal moments of inertia from the box model, in g·m².  Euler\'s equations make '
                     'the difference between them matter: gravity gradient torque grows with it.', 'attitude_dynamics'),
    'bus.cg_offset': H('Centre-of-mass offset', 'Drag and solar pressure push on the centre of area; offset from the '
                       'centre of mass, that push becomes a torque.', 'disturbance_torques'),
    'bus.residual_dipole': H('Residual magnetic dipole', 'Unshielded currents and magnetised parts make the '
                             'spacecraft a weak magnet, so the Earth\'s field twists it.  Often the largest '
                             'disturbance on a CubeSat.', 'disturbance_torques'),
    'bus.solar_faces': H('Solar arrays', 'Faces that carry cells.  Power depends on how squarely they face the Sun, '
                         'so attitude decides the energy budget.', 'operations', 'The power budget'),
    'bus.disturbances': H('Disturbance torques', 'Gravity gradient, residual dipole, aerodynamic drag and solar '
                          'pressure.  Switch them off one at a time to see which one matters.', 'disturbance_torques'),
    'act.rods': H('Torque rods', 'An electromagnet: dipole m in the field B gives torque m × B.  No torque along B, so '
                  'three rods still control only two axes at any instant.', 'magnetic_field', 'Why'),
    'act.add_rod': H('Add a rod', 'Pick a face or an internal axis.  Or click a face of the 3D bus.', 'magnetic_field'),
    'act.wheels': H('Reaction wheels', 'Spin a flywheel one way and the body turns the other.  Precise and fast, '
                    'but each wheel fills up with momentum and must be unloaded.', 'reaction_wheels'),
    'act.add_wheel': H('Add a wheel', 'One wheel per axis gives three-axis control; a fourth gives redundancy.',
                       'reaction_wheels'),
    'sensors.list': H('Sensor suite', 'The sensors on board, where they are mounted and which way they look.  Tick to '
                      'fly a sensor; untick to see the flight software cope without it.', 'state_estimation'),
    'sensors.add': H('Add a sensor', 'Choose a type and a catalogue product; its error model comes from the '
                     'datasheet, with every value\'s source shown.', 'state_estimation'),
    'sensors.datasheet': H('Datasheet', 'Every value in this sensor\'s model, where it came from, and whether it was '
                           'checked against the manufacturer\'s published sheet.', 'gyroscopes_imu'),
    'sensors.unit': H('Hardware unit', 'A number gives one physical spacecraft: its fixed errors (misalignment, '
                      'scale factor, hard iron) repeat every run, so a calibration fitted on it can be uploaded.  '
                      'Blank: a new unit each run.', 'flight_units'),
    'sensors.calibration': H('Uploaded calibration', 'Corrections fitted on the ground from telemetry and uploaded '
                             'to the flight software.  They belong to the unit they were fitted on.',
                             'ground_calibration'),
    'control.law': H('Control law', 'B-dot to stop a tumble, rate damping, PD or PID or LQR pointing, a calibration '
                     'manoeuvre or a sun-safe spin.  Each lesson explains the law and its gains.', 'pd_control'),
    'control.estimator': H('Estimator', 'How readings become an attitude: raw sensors with a vector method, a '
                           'multiplicative EKF that also estimates gyro bias, or perfect knowledge to isolate control '
                           'from estimation.', 'kalman_filtering'),
    'control.fsw_rate': H('Flight-software rate', 'How often the flight software runs.  Slower costs phase margin: '
                          'a sample-and-hold is a delay.', 'discrete_control'),
    'control.fsw_target': H('Where the flight software runs', 'Python in this process, Python through the byte '
                            'format, or the C++ flight software in a separate process over pipes.',
                            'flight_software_interface', 'Software-'),
    'control.initial': H('Initial state', 'Attitude and body rates at the start, and the attitude to hold.  A tumble '
                         'of 5–10 °/s is typical after separation.', 'attitude_dynamics', 'Quaternion'),
    'orbit.elements': H('Orbital elements', 'Size, shape and orientation of the orbit, and where the spacecraft starts '
                        'on it.  Altitude sets drag and field strength; inclination sets which stations it sees.',
                        'orbital_mechanics', 'Keplerian'),
    'orbit.epoch': H('Epoch', 'The start date (Julian date).  It sets the Sun\'s direction, the Earth\'s rotation and '
                     'the solar cycle.', 'geomagnetic_field', 'The field turns'),
    'orbit.duration': H('Duration and output step', 'How long to fly and how often to record.  One orbit is about '
                        '94 minutes at 500 km.', 'simulation_fidelity'),
    'orbit.fidelity': H('Fidelity', 'Quick for a first answer in seconds; Standard for realistic sensor errors, drag '
                        'and the full IGRF field; High for a 10 Hz operational picture.', 'simulation_fidelity'),
    'mission.enabled': H('Fly mission phases', 'Off: one control law.  On: the flight software\'s mode manager '
                         'flies the mission, and a ground team commands it during station contacts.', 'modes'),
    'mission.phases': H('Mission phases', 'Separation, sun-safe and first contact, commissioning, nominal and the first '
                        'image.  Each has an exit criterion and a time limit.', 'operations', 'Mission phases'),
    'mission.layout': H('Hardware layout', 'The RefSat-6 flight layout: array on +Y, imager on −Z, star tracker canted '
                        'away from the Earth, wheels and rods.  Guidance needs those axes.', 'guidance'),
    'mission.stations': H('Ground stations', 'Where the ground team can talk to the spacecraft.  A polar station sees '
                          'a sun-synchronous orbit on most passes.', 'operations', 'Ground contacts'),
    'mission.targets': H('Imaging targets', 'Fields the planner may schedule.  It picks windows where a target passes '
                         'within the imager\'s reach.', 'operations', 'Planning imaging'),
    'faults.list': H('Faults', 'Each fault acts on the truth side only: the flight software has to notice it from its '
                     'sensors, just as on orbit.', 'fdir', 'Fault injection'),

    # --- the 3D view ----------------------------------------------------------------------
    'scene.view': H('3D view', 'The spacecraft as configured and, after a run, as it flew.  Drag to orbit, scroll to '
                    'zoom.  Click a face to place a rod, sensor or array.', 'reference_frames', 'Spacecraft Body'),
    'scene.mode': H('View', 'Bus: the spacecraft up close, turning with its attitude.  Orbit: the Earth, the orbit '
                    'and where the spacecraft is.', 'reference_frames'),
    'scene.axes': H('Body axes', 'Red x, green y, blue z: the frame every sensor reading and torque is expressed in.',
                    'reference_frames', 'Spacecraft Body'),
    'scene.sun': H('Sun direction', 'Where the Sun is, from the spacecraft.  Arrays want it; the star tracker must '
                   'never look near it.', 'reference_frames', 'Heliocentric'),
    'scene.nadir': H('Nadir', 'Straight down to the Earth\'s centre: where an Earth-observation imager points.',
                     'reference_frames', 'Local Vertical'),
    'scene.field': H('Magnetic field', 'The Earth\'s field at the spacecraft (IGRF).  Rods can only torque '
                     'perpendicular to it.', 'geomagnetic_field'),

    # --- the timeline ---------------------------------------------------------------------
    'timeline.slider': H('Timeline', 'Scrub through the run: the 3D view and every chart\'s cursor follow.  Click any '
                         'chart to jump there.  Space plays; arrows step.'),
    'timeline.events': H('Events', 'Diamonds mark flight-software events (red: faults) and the ground team\'s actions '
                         '(green).  Click one to jump to it.', 'fdir'),
    'timeline.play': H('Play', 'Plays the run.  Space toggles; the speed menu sets how fast.'),

    # --- pages ----------------------------------------------------------------------------
    'page.attitude': H('Attitude & Power', 'Is the spacecraft pointing where it should, how fast is it turning, what '
                       'torque did control spend, and how much power did the arrays make?', 'attitude_dynamics'),
    'page.estimation': H('Estimation', 'What the flight software believed against the truth: the gap is knowledge '
                         'error, and the filter\'s honesty check.', 'state_estimation', 'Truth'),
    'page.navigation': H('Navigation', 'The onboard orbit against the truth, and the GNSS-disciplined clock.',
                         'onboard_navigation'),
    'page.actuators': H('Actuators', 'What the flight software asked of each actuator, what it got, and how full the '
                        'wheels are.', 'reaction_wheels'),
    'page.disturbances': H('Disturbances', 'The environment\'s torques and the momentum they would build up.',
                           'disturbance_torques'),
    'page.calibration': H('Calibration', 'Ground calibration fitted to this run\'s telemetry and graded against truth, '
                          'with an Upload button for a named unit.', 'ground_calibration'),
    'page.modes': H('Modes & Ops', 'The mode manager\'s decisions, the battery, the units FDIR isolated, and every '
                    'event and ground action in order.', 'modes'),
    'page.telemetry': H('Telemetry', 'What actually reached the ground: packets through the link, the recorder, and '
                        'the link margin.  The ground knows nothing else.', 'telemetry_packets'),
    'page.trends': H('Trends', 'The operations console: limits, when each was first crossed, fits and forecasts.  '
                     'Faults that trip nothing on board show up here.', 'trending'),
    'page.drill': H('Drill', 'A hidden fault, telemetry only.  Diagnose the unit, the fault and the onset, then read '
                    'the debrief.', 'anomaly_resolution'),
    'page.frequency': H('Frequency Response', 'The pointing loop broken open: margins, Bode, Nichols, Nyquist and '
                        'sensitivity, checked against the full simulation.', 'loop_shaping'),
    'page.pointing': H('Pointing Budget', 'One imaging strip\'s pointing errors in ECSS terms, and the geolocation '
                       'budget they feed.', 'pointing_budget'),
    'page.design': H('Design', 'Actuator sizing margins and the PID gain trade.', 'actuator_sizing'),
    'page.lifetime': H('Lifetime', 'What three years use up, and how the orbit decays through the solar cycle.',
                       'lifetime'),
    'page.log': H('Event log', 'Every flight-software event (red: faults) and ground action, in time order.  Click a '
                  'line to jump the timeline there.', 'fdir'),

    # --- charts ---------------------------------------------------------------------------
    'chart.attitude_error': H('Attitude error', 'The angle between the attitude flown and the one wanted.  For B-dot '
                              'there is no target; watch the rates instead.', 'pd_control'),
    'chart.body_rates': H('Body rates', 'Spin about each body axis.  Detumbling drives these toward the orbit rate '
                          '(about 0.06 °/s), not to zero.', 'bdot_control', 'Algorithm'),
    'chart.control_torque': H('Control torque', 'Magnetic torque m × B plus wheel torque.  Rod torque is tiny '
                              '(micro-newton-metres) and can never point along the field.', 'magnetic_field', 'Why'),
    'chart.solar_power': H('Solar power', 'Array output as a fraction of full sun; shaded spans are eclipse.  A '
                           'tumble averages the cosine; pointing the array at the Sun raises it.', 'operations',
                           'The power budget'),
    'chart.knowledge_error': H('Knowledge error', 'Estimate minus truth.  Shading shows where the attitude came '
                               'from: star tracker, sun and field, or the gyro dead-reckoning between fixes.',
                               'state_estimation', 'Truth'),
    'chart.rate_error': H('Rate error and gyro bias', 'The rate the flight software used minus the truth.  An '
                          'uncorrected gyro is off by its bias; the MEKF estimates and removes it.', 'gyroscopes_imu'),
    'chart.nees': H('Is the filter honest?', 'NEES compares the actual error with the filter\'s own covariance.  '
                    'Inside the band: honest.  Above it: overconfident, the dangerous case.', 'kalman_filtering',
                    'Is the filter honest'),
    'chart.sensor_availability': H('Sensor availability', 'Gaps are where a sensor gave nothing: eclipse for the sun '
                                   'sensor, the Sun or Earth in the star tracker\'s keep-out, a failure.',
                                   'star_trackers', 'Why it goes blind'),
    'chart.nav_position': H('Orbit position error', 'Onboard minus true position in radial, along-track and '
                            'cross-track, inside the filter\'s own ±3σ.  Along-track grows fastest without fixes.',
                            'onboard_navigation', 'The extended Kalman'),
    'chart.nav_velocity': H('Orbit velocity error', 'The same for velocity, in mm/s.  A velocity error becomes an '
                            'along-track position error that grows every orbit.', 'orbit_propagation',
                            'How the error grows'),
    'chart.nav_satellites': H('GNSS satellites', 'How many satellites the receiver tracks; it needs four for a fix.  '
                              'The antenna sees fewer as it tilts away from the zenith.', 'gnss_errors',
                              'The antenna and the attitude'),
    'chart.clock_error': H('GNSS-disciplined clock', 'On-board time minus true time.  Locked to the receiver\'s pulse '
                           'it holds tens of nanoseconds; in holdover it drifts with the crystal.', 'gnss_time',
                           'Acquisition and holdover'),
    'chart.actuator_rods': H('Rod dipole: commanded vs delivered', 'Dashed is the request, solid what the rods gave.  '
                             'They part when a rod saturates or a fault holds it.', 'magnetic_field'),
    'chart.actuator_wheels': H('Wheel torque: commanded vs delivered', 'A wheel that stops following its command is '
                               'how FDIR spots a failed wheel.', 'fdir', 'Detect'),
    'chart.wheel_momentum': H('Wheel momentum', 'Disturbances fill the wheels; the rods unload them.  A wheel at its '
                              'limit can no longer torque in that direction.', 'reaction_wheels', 'Saturation'),
    'chart.disturbance_torque': H('Disturbance torque', 'The size of each environmental torque.  Which one dominates '
                                  'depends on altitude, attitude and the bus.', 'disturbance_torques', 'Four torques'),
    'chart.disturbance_momentum': H('Stored momentum', 'Integrated in inertial axes: cyclic torques cancel over an '
                                    'orbit, secular ones keep growing and must be dumped.', 'disturbance_torques',
                                    'Cyclic vs secular'),
    'chart.cal_magnetometer': H('Magnetometer calibration', 'Error against the true field, before and after the '
                                'ellipsoid fit and alignment.  Fitted left of the line, graded right of it.',
                                'ground_calibration', 'Magnetometer'),
    'chart.cal_gyro': H('Gyro calibration', 'Rate error before and after fitting scale factor and alignment against '
                        'star-tracker rates.', 'ground_calibration', 'Gyro against'),
    'chart.modes': H('Mode timeline', 'System mode (SAFE, COMMISSIONING, NOMINAL) bounds the ADCS mode.  Purple lines '
                     'mark mission phases.', 'modes', 'System modes'),
    'chart.mode_pointing': H('Pointing error in each mode', 'Against whatever the mode points at; in sun-safe, the '
                             'array normal to the Sun.', 'modes'),
    'chart.battery': H('Battery', 'State of charge with the mode manager\'s thresholds: below safe, it drops '
                       'everything but survival.', 'operations', 'The power budget'),
    'chart.isolated_units': H('Units isolated by FDIR', 'When fault protection took each unit out of use.',
                              'fdir', 'Detect'),
    'chart.telemetry_param': H('A housekeeping parameter', 'As the ground archive holds it: real-time samples during '
                               'contacts, played-back samples from the recorder, quantised to their telemetry '
                               'resolution.', 'reading_telemetry'),
    'chart.link_margin': H('Link margin', 'Received signal above what the data rate needs.  Below 0 dB packets fail '
                           'their CRC; CDH-002 asks for 3 dB.', 'link_budget', 'From margin'),
    'chart.recorder': H('Recorder', 'Recorded housekeeping waits on board until a pass plays it back.  It must never '
                        'fill.', 'data_budget', 'The recorder'),
    'chart.trend': H('Trend', 'One parameter as received, with its limits and a fit.  A ramp fit finds when a drift '
                     'began; a step fit finds a jump.', 'trending', 'Fits'),
    'chart.orbit_stats': H('Per-orbit statistics', 'Minimum, mean and maximum each orbit: a slow change hides inside '
                           'orbital cycles until you look per orbit.', 'trending', 'Per-orbit'),
    'chart.db_recorder': H('Recorder over two days', 'The backlog between passes.  CDH-001 wants it under half the '
                           'recorder.', 'data_budget'),
    'chart.db_wait': H('Wait to the ground', 'Hours from recording a sample to the ground having it.', 'data_budget'),
    'chart.db_margin': H('Margin against elevation', 'Low passes are far away and lose the most signal.',
                         'link_budget'),
    'chart.db_contacts': H('Contacts', 'Each pass\'s highest elevation, per station.', 'operations', 'Ground contacts'),
    'chart.bode_mag': H('Bode magnitude', 'Loop gain against frequency; where it crosses 0 dB sets the bandwidth.',
                        'loop_shaping', 'Gain, phase'),
    'chart.bode_phase': H('Bode phase', 'The bar at crossover is the phase margin: how much extra delay the loop '
                          'could take before it oscillates.', 'loop_shaping', 'Gain, phase'),
    'chart.nichols': H('Nichols', 'Gain against phase.  Staying out of the box around −180° means meeting both '
                       'margins.', 'loop_shaping', 'Three plots'),
    'chart.nyquist': H('Nyquist', 'The loop near −1.  Inside the circle, disturbances are amplified more than twice.',
                       'loop_shaping', 'Peak sensitivity'),
    'chart.sensitivity': H('Sensitivity', '|S| is how much of a disturbance gets through; |T| how much noise reaches '
                           'the output.  They trade against each other.', 'loop_shaping', 'Peak sensitivity'),
    'chart.validation': H('Model against simulation', 'A step response from the linear model and from the full '
                          'nonlinear simulation.  If they agree, the margins mean something.', 'loop_shaping',
                          'Checking the model'),
    'chart.focal_plane': H('Focal plane', 'Where the line of sight actually pointed, relative to where it was '
                           'commanded, through one strip.', 'pointing_budget', 'Errors on the line'),
    'chart.ape': H('Absolute pointing error', 'Along- and across-track pointing error over the strip, with the '
                   'knowledge error.', 'pointing_budget', 'The vocabulary'),
    'chart.geolocation': H('Geolocation budget', 'Each contributor to where a pixel lands on the ground, simulated or '
                           'allocated, added by root sum of squares.', 'geolocation', 'The geolocation budget'),
    'chart.rpe': H('Relative pointing error', 'How much the line of sight wanders within a window: what smears an '
                   'image.', 'pushbroom_imaging', 'TDI and smear'),
    'chart.sizing': H('Actuator margins', 'Capability over demand, against the margin each design phase requires '
                      '(GSFC-STD-1000).', 'actuator_sizing', 'Margin'),
    'chart.gain_trade': H('Gain trade', 'Pointing error against bandwidth for each damping ratio: too low lets '
                          'disturbances through, too high passes noise.', 'gain_design', 'Why pointing error'),
    'chart.allowances': H('Allowances used', 'Each wear limit\'s share used in three years; 100% is the limit.',
                          'lifetime'),
    'chart.decay': H('Orbit decay', 'Altitude through the solar cycle; the mission ends where the rods run out of '
                     'authority, before re-entry.', 'lifetime', 'Orbit decay'),
    'chart.limit_table': H('Limit table', 'Every trended parameter: now, worst, its yellow and red limits, its status '
                           'and when it first left its limits.  Pick a row to see its trend.', 'trending'),
    'chart.ground_events': H('Events received', 'The flight software\'s events as the ground got them, dated by the '
                             'time correlation.', 'reading_telemetry'),

    # --- the drill ----------------------------------------------------------------------
    'drill.form': H('Diagnosis', 'Name the unit, the fault and when it began.  Onset is worth the most and is the '
                    'hardest: FDIR events come a persistence time after the fault.', 'anomaly_resolution',
                    'The method'),
    'drill.debrief': H('Debrief', 'The truth, your score, the signature you should have seen, and what the team '
                       'would do next.', 'anomaly_resolution', 'Afterwards'),
}

# Topics for classes whose fields are declared with params.param
CLASS_TOPICS = {
    'BdotDetumble': 'bdot_control', 'GyroRateDamping': 'gyroscopes_imu', 'PDPointing': 'pd_control',
    'PDWheels': 'reaction_wheels', 'PIDWheels': 'pid_control', 'LQRWheels': 'lqr_control',
    'CalibrationManeuver': 'ground_calibration', 'SunSafeSpin': 'sun_safe', 'FreeTumble': 'attitude_dynamics',
    'RateFromGyro': 'attitude_determination', 'MekfEstimator': 'kalman_filtering', 'PerfectKnowledge': 'state_estimation',
    'NavConfig': 'onboard_navigation', 'PowerSystem': 'operations', 'CdhConfig': 'data_budget',
    'RadioLink': 'link_budget', 'ModeConfig': 'modes', 'MissionOperations': 'operations', 'Fidelity': 'simulation_fidelity',
    'IMU': 'gyroscopes_imu', 'Magnetometer': 'magnetometers', 'StarTracker': 'star_trackers',
    'SunSensor': 'state_estimation', 'CoarseSunSensors': 'state_estimation', 'GnssReceiver': 'gnss_errors',
    'SingleRun': 'simulation_fidelity', 'MonteCarlo': 'monte_carlo', 'TipOffMonteCarlo': 'tipoff_monte_carlo',
    'LinearAnalysis': 'loop_shaping', 'PointingBudgetAnalysis': 'pointing_budget', 'GainDesignAnalysis': 'gain_design',
    'SizingAnalysis': 'actuator_sizing', 'DataBudgetAnalysis': 'data_budget', 'AnomalyDrillAnalysis': 'anomaly_resolution',
    'LifetimeAnalysis': 'lifetime',
}


ANALYSIS_TEXT = {
    'SingleRun': 'One flight of the configuration, start to end.',
    'MonteCarlo': 'Many flights with dispersed initial conditions, noise and hardware: the spread, not one lucky case.',
    'TipOffMonteCarlo': 'Separation recovery from tip-offs at the corners of the ADCS-001 envelope.',
    'LinearAnalysis': 'The pointing loop linearised in discrete time: Bode, Nichols, Nyquist and margins.',
    'PointingBudgetAnalysis': 'One imaging strip flown and its pointing and geolocation errors budgeted.',
    'GainDesignAnalysis': 'A sweep of PID bandwidth and damping for the lowest pointing error that keeps margins.',
    'SizingAnalysis': 'Wheel and rod capability against the demands the requirements set, with phase margins.',
    'DataBudgetAnalysis': 'Two days of contacts: recorder backlog, data latency and link margin.',
    'AnomalyDrillAnalysis': 'Three orbits with a hidden fault: diagnose it from telemetry, then a graded debrief.',
    'LifetimeAnalysis': 'Battery cycles, wheel revolutions and orbit decay over the three-year mission.',
}


def field_key(cls, name: str) -> str:
    return f'field.{cls.__name__ if isinstance(cls, type) else type(cls).__name__}.{name}'


def _class_topic(cls) -> str:
    topic = CLASS_TOPICS.get(cls.__name__)
    if topic:
        return topic
    return getattr(cls, 'topic', '') or ''


def hint(key: str) -> Hint | None:
    """The hint for a key: a written one, or a field's own label and hint text."""
    if key in HINTS:
        return HINTS[key]
    kind, _, name = key.partition('.')
    if kind == 'fault':
        from ..faults import FAULT_TYPES
        c = next((c for c in FAULT_TYPES if c.key == name), None)
        return Hint(c.label, c.detail, c.topic) if c else None
    if kind == 'analysis':
        c = _FIELD_CLASSES.get(name)
        return Hint(c.name, ANALYSIS_TEXT.get(name, ''), _class_topic(c)) if c else None
    if kind == 'sensor':
        c = _FIELD_CLASSES.get(name)
        return Hint(c.label, f'A {c.label.lower()} modelled from its datasheet.  Expand to edit its error '
                    'model; untick to fly without it.', _class_topic(c)) if c else None
    if key.startswith('field.'):
        _, cls_name, name = key.split('.', 2)
        cls = _FIELD_CLASSES.get(cls_name)
        if cls is None:
            return None
        from dataclasses import fields
        f = next((f for f in fields(cls) if f.name == name), None)
        if f is None or 'label' not in f.metadata:
            return None
        text = f.metadata.get('hint') or f'{f.metadata["label"]} for the {cls.__name__} model.'
        return Hint(f.metadata['label'], text, _class_topic(cls))
    return None


def _field_classes() -> dict:
    """Every class whose fields the GUI renders from `param` declarations."""
    from ..analysis import ANALYSES
    from ..comms.cdh import CdhConfig
    from ..comms.link import RadioLink
    from ..control.laws import CONTROL_LAWS
    from ..estimation import ESTIMATORS
    from ..faults import FAULT_TYPES
    from ..fsw.modes import ModeConfig
    from ..fsw.navigation import NavConfig
    from ..ops.phases import MissionOperations
    from ..physics.power import PowerSystem
    from ..sensors import SENSOR_TYPES
    classes = [*CONTROL_LAWS, *ESTIMATORS, *FAULT_TYPES, *ANALYSES, *SENSOR_TYPES,
               NavConfig, PowerSystem, CdhConfig, RadioLink, ModeConfig, MissionOperations]
    return {c.__name__: c for c in classes}


_FIELD_CLASSES = _field_classes()


def browser_hints(keys) -> dict:
    """{key: {title, text, topic}} for the keys a page renders (sent once to the browser)."""
    out = {}
    for k in keys:
        h = hint(k)
        if h is not None:
            out[k] = dict(title=h.title, text=h.text, topic=h.topic)
    return out


def all_browser_hints() -> dict:
    from ..faults import FAULT_TYPES
    from ..sensors import SENSOR_TYPES
    from ..analysis import ANALYSES
    keys = list(HINTS) + [f'fault.{c.key}' for c in FAULT_TYPES] + [f'sensor.{c.__name__}' for c in SENSOR_TYPES]
    keys += [f'analysis.{c.__name__}' for c in ANALYSES]
    from dataclasses import fields
    for name, cls in _FIELD_CLASSES.items():
        keys += [f'field.{name}.{f.name}' for f in fields(cls) if 'label' in f.metadata]
    return browser_hints(keys)
