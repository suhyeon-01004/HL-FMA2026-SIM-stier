# Autoware MPC source

The lateral controller uses the Autoware.AI `mpc_follower` kinematic model,
MPC matrix construction, and qpOASES hot-start solver vendored by
`https://github.com/suhyeon-01004/MOLIT2026-stier1` at commit `8b3e819`.
The ROS 1 message adapter was replaced only for this repository's ROS 2
`/local_path`, `/ego_status`, and `/ctrl_cmd` contracts. Speed-cap and
longitudinal feedback logic live outside the MPC package. Vehicle values were
changed to the VTD `HyundaiIoniq6_23` definition:
2.944 m wheelbase and 0.48 rad maximum road-wheel steering angle. The command
to effective steering gain is 1.0 because the VTD bridge consumes road-wheel
angle directly.

Autoware source remains under Apache-2.0. The bundled qpOASES solver remains
under LGPL-2.1; its license is stored in `vendor/qpoases/LICENSE`.
