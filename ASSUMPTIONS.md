# Scenario-independent assumptions

The following assumptions are explicit in, or implicit in interpreting, simulation notebooks and
their shared simulation code. They are assumptions, not established facts.

## Safety comparison

- **ADS representation:** ACC combined with AEB adequately represents the ADS
  whose safety is being assessed.
- **Human reference:** IDM+ with the selected parameters adequately represents
  the competent human driver used as the safety benchmark.
- **Comparable exposure:** It is appropriate to compare the ADS and human using
  the same sampled distribution of scenario parameters.
- **Relevant outcomes:** Collision probability, minimum time to collision
  (TTC) and the modelled injury probability are relevant indicators for the
  intended safety comparison.
- **Conditional interpretation:** A result for a scenario category represents
  safety conditional on that category and its modelled conditions, not
  automatically overall driving safety.

## Scenario data and sampling

- **Database completeness:** The database includes all scenario types and
  conditions relevant to the intended safety assessment.
- **Representativeness:** The scenario database adequately represents the
  situations and population to which the results are intended to apply.
- **Coverage:** The database contains enough variation, including relevant
  rare situations, to estimate the parameter distribution.
- **Equal weighting:** Treating each database record equally is appropriate for
  the intended scenario population.
- **Data quality:** Recorded states and derived parameters are sufficiently
  accurate, consistently measured and expressed in compatible units.
- **Selected parameters:** The parameters extracted from the database capture
  the scenario variation needed to estimate the outcomes.
- **Unselected information:** Recorded details not used by the simulation do
  not materially change the conclusions.
- **Distribution model:** A Gaussian kernel density estimate (KDE) adequately
  represents the joint distribution of the selected parameters.
- **Smoothing:** The KDE scaling and bandwidth produce a sufficiently
  realistic distribution, including in its tails.
- **Synthetic scenarios:** KDE-generated combinations, including values
  beyond the observed data, are plausible when they pass the validity check.
- **Validity boundaries:** The selected validity checks exclude combinations
  that should not be part of the modelled population.
- **Weather-independent distribution:** The same scenario-parameter
  distribution is suitable for baseline and rain conditions, despite possible
  changes in exposure and driving behaviour.
- **Independent reaction time:** Human reaction time is independent of the
  sampled scenario parameters.
- **Reaction-time distribution:** A positive lognormal reaction time with mean
  0.92 s and standard deviation 0.28 s adequately represents the human
  benchmark.

## Road, vehicles and motion

- **Two-vehicle interaction:** A leading vehicle and a following ego vehicle
  are sufficient to represent the interactions relevant to the outcome.
- **Longitudinal motion:** One-dimensional motion is sufficient for estimating
  the relevant TTC and collision outcomes.
- **Lateral behaviour:** Detailed lateral movement, steering and evasive
  manoeuvres do not need to be simulated for the intended comparison.
- **Other road users:** Traffic beyond the simulated leader and follower does
  not materially affect the outcomes.
- **Road environment:** Road boundaries and other omitted road characteristics
  do not materially affect the outcomes.
- **Leader response:** The leader's prescribed motion is adequate without
  modelling its response to the follower.
- **Gap definition:** The difference between the simulated vehicle positions
  correctly represents the longitudinal gap relevant to contact.
- **Vehicle geometry:** Explicit vehicle lengths and shapes are unnecessary
  given the chosen position and gap conventions.
- **Nonnegative speed:** Preventing the follower from moving backwards is
  appropriate for the situations being assessed.

## Human driver

- **Behaviour model:** IDM+ adequately describes the human's longitudinal
  response to the leader.
- **Desired speed:** The human's desired speed can be represented by the ego
  vehicle's initial speed.
- **Following behaviour:** A desired time headway of 1.1 s and standstill
  safety distance of 2 m are appropriate for the human benchmark.
- **Driver parameters:** The selected IDM+ acceleration, deceleration and
  free-flow parameters adequately represent the intended human behaviour.
- **Driver variability:** Variation in reaction time is sufficient for the
  comparison without sampling other human-model parameters.
- **Response delay:** A fixed reaction time per simulation, applied as a delay
  in acceleration commands, adequately represents human response.
- **Omitted human factors:** Distraction, fatigue, impairment, missed
  detections and random driving errors need not be explicitly modelled for
  this competent-human benchmark.
- **Visibility cutoff:** A fixed viewing-distance cutoff adequately represents
  whether the human can respond to the leader.
- **In-range perception:** Within the viewing range, the human can be modelled
  using the exact simulated gap, ego speed and relative speed.
- **Rain adaptation:** Keeping the human's desired speed, desired headway and
  reaction-time distribution unchanged in rain is adequate for the analysis.

## ADS sensing and control

- **ACC behaviour:** The selected ACC gains, desired headway and safety-distance
  rule adequately represent the ADS's longitudinal control.
- **Desired speed:** The initial ego speed is an appropriate ACC desired speed.
- **Detection cutoff:** A fixed sensor range adequately represents whether
  ACC+AEB detects the leader.
- **In-range sensing:** Exact simulated gap and relative speed adequately
  represent the ADS's in-range measurements, without explicit sensor noise,
  false detections, missed detections or tracking errors.
- **Controller delay:** No additional ACC+AEB reaction delay beyond the
  discrete integration and update sequence is needed.
- **AEB trigger:** The implemented `TTC = gap / relative_speed < 1 s` trigger is an
  adequate representation of AEB activation, including its behaviour when
  relative speed is not positive.
- **AEB state:** The implemented latched AEB state and its interaction with
  the out-of-range and post-collision cruise-control branches are adequate.
- **AEB braking:** A requested emergency deceleration of 10 m/s², limited by
  the available deceleration, adequately represents the AEB system.
- **Omitted ADS dynamics:** Brake build-up, actuator dynamics, hardware
  failures and vehicle-to-vehicle ADS variation do not need to be represented
  explicitly for the comparison.

## Rain, visibility and friction

- **Rain proxies:** Changes in braking capability and detection range are
  sufficient proxies for rain's relevant effects on safety.
- **Baseline braking:** A maximum available deceleration of 10 m/s²
  appropriately represents the baseline condition for both vehicles.
- **Rain braking:** A maximum available deceleration of 3 m/s² appropriately
  represents the modelled low-friction condition for both vehicles.
- **Friction approximation:** Associating the 3 m/s² limit with a friction
  coefficient of approximately 0.3 is adequate without an explicit tyre-road
  friction model.
- **Constant braking capability:** Available deceleration can be treated as
  constant during each simulation and equal for the human and ADS vehicles.
- **Human visibility:** Viewing ranges of 150 m in the baseline and 60 m in the
  rain case adequately represent human visibility.
- **ADS visibility:** The sensor range actually configured in each notebook
  adequately represents ADS detection in that condition. In particular,
  `max_view` does not change ACC+AEB's `sensor_range`; the applied rain range
  therefore depends on which parameter the notebook passes.
- **Other rain effects:** Spray, glare, occlusion, contrast changes and
  detection errors need not be modelled separately from the range cutoff.
- **Traffic adaptation:** Changes in surrounding traffic behaviour and
  scenario frequency caused by rain need not be included in these conditional
  comparisons.

## Numerical simulation and collision detection

- **Time resolution:** A 0.01 s time step is sufficiently accurate for the
  relevant vehicle response, TTC, collision timing and impact speed.
- **Update order:** The implemented leader-then-follower update order and
  acceleration queue do not materially distort the comparison.
- **Contact criterion:** A gap becoming negative after being nonnegative is an
  adequate indicator of impact.
- **Impact speed:** Relative speed at the detected gap crossing adequately
  approximates the impact speed without interpolating contact between steps.
- **Stopping criterion:** Stopping after the gap is considered increasing or
  an impact occurs, subject to the configured minimum time and 100 s limit,
  does not omit outcomes relevant to the estimate.
- **Stopping margin:** Treating a gap change within 0.001 m as sufficiently
  nondecreasing is acceptable for termination.
- **Post-impact behaviour:** Damage, momentum transfer, rebound and secondary
  collisions need not be modelled to estimate the reported outcomes.

## TTC, collision and injury

- **TTC projection:** A TTC based on current gap and relative speed, assuming
  current speeds continue, is a useful surrogate for the risk being assessed.
- **TTC boundaries:** Considering positive TTC values and using the
  initialized 1000 s value when no smaller positive TTC is found is adequate
  for the intended analysis.
- **Collision classification:** A negative simulation result is an adequate
  indicator of a collision for the probability calculation.
- **No-collision injury:** A simulation without a collision has zero injury
  probability under the selected injury model.
- **Impact speed change:** Half the relative impact speed adequately
  approximates the speed change used by the injury model.
- **Injury model:** The logistic injury expression, its coefficients, units
  and injury definition are applicable to the simulated impacts.
- **Omitted injury factors:** Vehicle mass, impact geometry, occupant
  characteristics, restraints and injury severity categories need not be
  represented explicitly for the intended injury estimate.

## Monte Carlo and importance sampling

- **Sample size:** 10,000 accepted Monte Carlo samples and 10,000 accepted
  importance samples per case are sufficient for the intended precision.
- **Tail selection:** The lowest 2% of Monte Carlo results identify an
  appropriate region for constructing the importance-sampling distribution.
- **Proposal coverage:** The fitted importance-sampling distribution covers
  the collision and injury regions that contribute meaningfully to risk.
- **Importance weights:** The original and proposal KDE densities and the
  rejection-rate correction provide suitable importance weights.
- **Reported uncertainty:** Sampling uncertainty is sufficient for the
  intended interpretation, even though uncertainty in the scenario data,
  fitted distributions, weather parameters and model form is not separately
  included in the printed uncertainty.
