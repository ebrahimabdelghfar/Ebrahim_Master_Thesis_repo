# Cover letter

21-September-2026

To the Editor-in-Chief  
*International Journal of Dynamics and Control*

**Manuscript:** Excitation-Aware On-Track System Identification at Full Scale: A  
Simulation Study  
**Article type:** Original Research

Dear Editor-in-Chief,

We submit the manuscript above for consideration in the *International Journal
of Dynamics and Control*. The work has not been published before, is not under
consideration elsewhere, and all four authors have approved this submission.

On-track system identification learns tire models from ordinary racing laps
instead of dedicated characterisation manoeuvres, and recent pipelines
demonstrate it on 1:10 scale platforms. We transplanted one such pipeline
unchanged to a full-scale vehicle in a simulator that publishes per-wheel
contact forces as ground truth, and it converged on a tire with less than half
the vehicle's grip ceiling, with most Pacejka coefficients resting on their
bounds. The manuscript explains why and corrects it.

The cause is an identifiability defect in the pipeline's own virtual-data step:
the friction that the synthetic rollout can demand is a property of the rollout
configuration and not of the tire. We state that as a closed-form
reachable-friction bound and confirm it on a grid over rollout speed, sweep
amplitude and true peak factor on a known tire. Two further defects share that
source. The residual the coefficients are fitted against depends on B, C and D
only through their product, so the peak factor is not recoverable from the
rollout at any excitation and must instead be measured on the recorded trace and
held. The loop that feeds each fit its own previous answer is a positive
feedback path rather than a contraction. We correct all three and gate the
model-to-controller interface on derived physical quantities (axle cornering
stiffness, understeer sign, critical speed and grip ceiling against the
trajectory's lateral demand) instead of on per-coefficient box constraints. We
then evaluate the result in closed loop with an MPC controller on two surfaces.
On a static surface 33% below the one the tire prior was measured on, axle
cornering stiffness is recovered to within 3.2% and the peak factor to 11%,
against an inherited configuration that overstates stiffness by 118-132%. On a
surface that loses half its grip under the moving vehicle, the corrected
pipeline tracks the decay rate to 7% and completes three timed laps at unchanged
lateral tracking error for 18% of lap time, where the inherited configuration
leaves the track.

We believe the work fits the journal's scope in vehicle dynamics, parameter
identification and model-based control. The excitation condition it makes
explicit applies to on-track identification generally, including the recursive
and filter-based alternatives, and the identifiability arguments are independent
of the particular pipeline that motivated them.

All results are obtained in simulation; the manuscript states explicitly which
conclusions are expected to transfer to hardware and which require a vehicle to
test. The scenario definitions, the exported result data, and the figure and
analysis generators are publicly released, as recorded in the data and code
availability statements on the title page.

Because the journal reviews double-blind, the manuscript and the supplementary
information carry no author name, affiliation, repository link or identifying
self-citation; all of these are on the separate title page. The authors declare
no competing interests, received no funding for this work, and the study
required no ethics approval, as it involved no human subjects, personal data,
live vertebrates or operation of a physical vehicle.

Thank you for your time and for considering this manuscript.

Sincerely,

Ebrahim Abdelghfar (corresponding author)  
On behalf of all authors  
ebrahimabdelghfar550@gmail.com

---

## Suggested reviewers (optional)

<!-- Editorial Manager asks for these on a separate screen, not in the letter
     body. Name three to four researchers outside your institution and with no
     recent co-authorship, each with an institutional email. Suitable areas:
     on-track or data-driven tire identification, autonomous racing stacks,
     friction estimation, and learning-based MPC. -->
