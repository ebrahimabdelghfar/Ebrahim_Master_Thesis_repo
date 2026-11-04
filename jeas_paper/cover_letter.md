# Cover letter

<!-- Set the date on the day of submission. Submit only after the IJDC
     manuscript of the same work has been withdrawn, and never alongside the
     Part D version in meche_paper/: the letter confirms the work is not under
     consideration elsewhere. -->
DD-Month-2026

To the Editor-in-Chief  
*Journal of Engineering and Applied Science*

**Manuscript:** Supervised Integration of On-Track Tire Identification with a  
Grip-Aware Model Predictive Path-Tracking Controller: A Full-Scale Simulation Study  
**Article type:** Research

Dear Editor-in-Chief,

We submit the manuscript above for consideration in the *Journal of Engineering
and Applied Science*. The work has not been published before and is not under
consideration for publication elsewhere, and all four authors have read and
approved this submission.

Tire models identified while a vehicle drives are now available from on-track
identification pipelines, and adaptive or learning-based model predictive
controllers can in principle use them. Less is documented about how such a
model enters a running control loop: which controller drives before an
admissible model exists, how admissibility is decided across process
boundaries, and how an identified change of grip reaches the constraints of a
controller whose optimisation problem is kept fixed.

The manuscript describes and evaluates one answer on a full-scale Formula
Student-class vehicle simulated in CARLA under ROS 2. A supervisory controller
manager starts the vehicle under pure pursuit and hands control to a linear
time-varying model predictive controller only after that controller has itself
accepted an identified Pacejka set. The predictive controller keeps a fixed
quadratic program and expresses the identified grip through a budget that cuts
the reference's speed, lateral and longitudinal limits. On a surface whose
effective friction halves under the moving vehicle, the integrated stack
completed three laps at 0.142 m root-mean-square lateral error with solve times
below 1.8 ms, while the same controller fed by a saturated identifier left the
track. A seven-arm ablation shows that the vehicle also left the track without
the grip budget or without its uncertainty tightening. The manuscript states
the limitations of single runs per configuration.

The work falls within the journal's scope in mechanical engineering (dynamics,
robotics and control) and electrical engineering (automatic control and
robotics). It addresses a practical integration problem of autonomous ground
vehicles and releases the software and data needed to reproduce it.

A related manuscript by the same
authors, "Excitation-Aware On-Track System Identification at Full Scale: A
Simulation Study", is under review at another journal. The two manuscripts
share the simulation platform and two closed-loop runs, but they report
different contributions: that manuscript concerns the identification method and
its accuracy, and this one concerns the supervisory integration of the
identified model with the path-tracking controller, the grip budget and a
controller ablation that appears only here. The present manuscript refers to it
in the text as unpublished work.

All results are obtained in simulation, so no ethics approval was required. The
scenario definitions, the exported result data and the figure generators are
released as recorded in the "Availability of data and materials" section. The
authors declare that they have no competing interests, and they received no
funding for this work.

Thank you for your time and for considering this manuscript.

Sincerely,

Ebrahim Abdelghfar (corresponding author)  
On behalf of all authors  
Faculty of Engineering, Ain Shams University, Cairo, Egypt  
ebrahimabdelghfar550@gmail.com

---

## Suggested reviewers (optional)

<!-- The submission system asks for these separately. Name three to four
     researchers outside your institutions with no recent co-authorship, each
     with an institutional email and an ORCID or Scopus ID. Suitable areas:
     friction-adaptive MPC, supervisory and switching control, vehicle path
     tracking at the handling limit, and autonomous racing stacks. -->
