# Cover letter

25-September-2026

To the Editor-in-Chief  
*International Journal of Dynamics and Control*

**Manuscript:** Supervised Integration of On-Track Tire Identification with a  
Grip-Aware Model Predictive Path-Tracking Controller: A Full-Scale Simulation Study  
**Article type:** Original Research

Dear Editor-in-Chief,

We submit the manuscript above for consideration in the *International Journal
of Dynamics and Control*. The work has not been published before, is not under
consideration elsewhere, and all four authors have approved this submission.

<!-- DECIDE BEFORE SUBMITTING: a companion manuscript on the identification
     method is under review at this journal. The manuscript does not cite it.
     Springer asks authors to disclose related manuscripts under consideration;
     if you disclose it, add a sentence here naming it and stating that the two
     papers share the simulation platform and two closed-loop runs but report
     different contributions (identification there, control integration here).
     The sentence above ("is not under consideration elsewhere") stays true,
     because it refers to this manuscript. -->

Tire models identified while a vehicle drives are now available from on-track
identification pipelines, and adaptive or learning-based model predictive
controllers can in principle use them. What is less documented is how such a
model enters a running control loop: which controller drives before an
admissible model exists, how admissibility is decided across process
boundaries, and how an identified change of grip reaches the constraints of a
controller whose optimisation problem is kept fixed.

The manuscript describes and evaluates one answer on a full-scale Formula
Student-class vehicle simulated in CARLA under ROS 2. A supervisory controller
manager starts the vehicle under pure pursuit and hands control to a linear
time-varying MPC only after the MPC has itself accepted an identified Pacejka
set. The MPC keeps a fixed quadratic program and expresses the identified grip
through a budget that cuts the reference's speed, lateral and longitudinal
limits, combining the identified peak friction, a binding-axle ceiling under
braking load transfer, a fast friction estimate with uncertainty tightening and
a friction ellipse. On a surface whose effective friction halves under the
moving vehicle, the integrated stack completed three laps at 0.139 m RMS lateral
error with solve times below 3.6 ms, while the same controller fed by a
saturated identifier left the track. The manuscript reports which budget terms
acted and which did not, states the limitations of a single-run comparison, and
defines a per-term ablation whose results are not yet included.

We believe the work fits the journal's scope in model-based control, vehicle
dynamics and supervisory control of switched systems.

All results are obtained in simulation. The scenario definitions, the exported
result data and the figure generators are released, as recorded in the data and
code availability statements on the title page. Because the journal reviews
double-blind, the manuscript carries no author name, affiliation, repository
link or identifying self-citation; these are on the separate title page. The
authors declare no competing interests, received no funding for this work, and
the study required no ethics approval.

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
     friction-adaptive MPC, supervisory and switching control, vehicle path
     tracking at the handling limit, and autonomous racing stacks. -->
