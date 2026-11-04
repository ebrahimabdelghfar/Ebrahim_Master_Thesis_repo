# Cover letter

DD-Month-2026

To the Editor-in-Chief  
*Proceedings of the Institution of Mechanical Engineers, Part D: Journal of Automobile Engineering*

**Manuscript:** Grip-aware model predictive path tracking with supervised on-track tire identification under decaying road friction  
**Article type:** Original Research Article

Dear Editor-in-Chief,

We submit the manuscript above for consideration in the *Journal of Automobile
Engineering*. The work has not been published before, is not under
consideration elsewhere, and all four authors have approved this submission.

A related manuscript by the same authors, "Excitation-Aware On-Track System
Identification at Full Scale: A Simulation Study", is under review at the
*International Journal of Dynamics and Control*. The two manuscripts share the
simulation platform and two closed-loop runs, but they report different
contributions. That manuscript concerns the identification method and its
accuracy. This one concerns the supervisory integration of the identified tire
model with the path-tracking controller, the grip budget that carries the
identified friction into the reference, and a controller ablation that appears
only here. The present manuscript treats the identifier as a source of tire
coefficients of unknown accuracy and refers to the companion manuscript in the
text.

Tire models identified while a vehicle drives are now available from on-track
identification pipelines, and adaptive or learning-based model predictive
controllers can in principle use them. Less is documented about how such a
model enters a running vehicle control loop: which controller drives before an
admissible model exists, how admissibility is decided across process
boundaries, and how an identified change of road friction reaches the
constraints of a path-tracking controller whose optimisation problem is kept
fixed.

The manuscript describes and evaluates one answer on a full-scale Formula
Student-class vehicle simulated in CARLA under ROS 2. A supervisory controller
manager starts the vehicle under pure pursuit and hands control to a linear
time-varying MPC only after the MPC has itself accepted an identified Pacejka
set. The MPC expresses the identified grip through a budget that cuts the
reference's speed, lateral and longitudinal limits, combining the identified
peak friction, a binding-axle ceiling under braking load transfer, a fast
friction estimate with uncertainty tightening and a friction ellipse. On a
surface whose effective friction halves under the moving vehicle, the
integrated stack completed three laps at 0.142 m RMS lateral error with solve
times below 1.8 ms, while the same controller fed by a saturated identifier left
the track. A seven-arm ablation shows that the vehicle also left the track
without the grip budget or without its uncertainty tightening. The manuscript
states the limitations of single runs per configuration.

We believe the work fits the journal's scope in vehicle dynamics, chassis and
path-tracking control, tire–road friction and automated vehicles.

The main text has 7 figures and 3 tables, within the journal's 10
illustrations, and about 6,600 words, which exceeds the usual 5,000. The
controller, its admission protocol and the grip budget each need their
equations for the results to be reproducible, and the evaluation reports one
integrated run, one comparison run and seven ablation runs. To limit the
length, the literature matrix, the interface list, the manager's tick
algorithm, the table of admitted tire sets, four secondary result figures and
the implementation-level limitations are in the supplementary material.

The authors used Claude Opus 5.5 (Anthropic), a generative AI tool, to condense,
edit and format the manuscript text and to convert it to the journal's LaTeX
template, as stated in the Acknowledgements. The authors reviewed and verified
all of its output and take full responsibility for the content.

All results are obtained in simulation. The scenario definitions, the exported
result data, the figure generators and the source code are released, as stated
in the data availability statement. The authors declare no conflicting
interests, received no funding for this work, and the study required no
ethical approval.

Thank you for your time and for considering this manuscript.

Sincerely,

Ebrahim Abdelghfar (corresponding author)  
On behalf of all authors  
Faculty of Engineering, Ain Shams University, Cairo, Egypt  
ebrahimabdelghfar550@gmail.com
