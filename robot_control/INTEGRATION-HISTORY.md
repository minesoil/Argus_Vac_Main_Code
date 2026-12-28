# Code history · 27–28 December 2026

Open **Preserved head** for an exact version. **Original diff** compares the two recorded commits. Several pull requests targeted the previous feature branch. These revisions all belong to the history of [the first integrated release](https://github.com/minesoil/Argus_Vac_Main_Code/commit/71ec1eb4a18955350beea201edfde0c3e8eea5e5) on `main`.

| Review | Scope | Original base | Preserved head | Original diff |
| --- | --- | --- | --- | --- |
| [#6](https://github.com/minesoil/Argus_Vac_Main_Code/pull/6) | V2.1 coverage memory and 48 trials | [main @ 4653e03](https://github.com/minesoil/Argus_Vac_Main_Code/tree/4653e036a0bc7e0348e21909a4cf3098a1739831) | [98624b0](https://github.com/minesoil/Argus_Vac_Main_Code/tree/98624b0d24efb3a4d37a4216016248005181f7cd) | [Compare](https://github.com/minesoil/Argus_Vac_Main_Code/compare/4653e036a0bc7e0348e21909a4cf3098a1739831...98624b0d24efb3a4d37a4216016248005181f7cd) |
| [#7](https://github.com/minesoil/Argus_Vac_Main_Code/pull/7) | V2.2 loop recovery and hour trial | [feature/v21-coverage @ 98624b0](https://github.com/minesoil/Argus_Vac_Main_Code/tree/98624b0d24efb3a4d37a4216016248005181f7cd) | [09e5297](https://github.com/minesoil/Argus_Vac_Main_Code/tree/09e52974cf5bde02d883bb5d4d8fef8135ff700a) | [Compare](https://github.com/minesoil/Argus_Vac_Main_Code/compare/98624b0d24efb3a4d37a4216016248005181f7cd...09e52974cf5bde02d883bb5d4d8fef8135ff700a) |
| [#8](https://github.com/minesoil/Argus_Vac_Main_Code/pull/8) | V3 mapping and route guidance | [feature/v22-recovery @ 09e5297](https://github.com/minesoil/Argus_Vac_Main_Code/tree/09e52974cf5bde02d883bb5d4d8fef8135ff700a) | [db3f79b](https://github.com/minesoil/Argus_Vac_Main_Code/tree/db3f79b9181b1e0221f4ed5e48f7567377339912) | [Compare](https://github.com/minesoil/Argus_Vac_Main_Code/compare/09e52974cf5bde02d883bb5d4d8fef8135ff700a...db3f79b9181b1e0221f4ed5e48f7567377339912) |
| [#9](https://github.com/minesoil/Argus_Vac_Main_Code/pull/9) | V3.1 wall registration | [feature/v3-offline @ db3f79b](https://github.com/minesoil/Argus_Vac_Main_Code/tree/db3f79b9181b1e0221f4ed5e48f7567377339912) | [f4ed2cf](https://github.com/minesoil/Argus_Vac_Main_Code/tree/f4ed2cf4840bd6535dce17147b9dcce72c989bd1) | [Compare](https://github.com/minesoil/Argus_Vac_Main_Code/compare/db3f79b9181b1e0221f4ed5e48f7567377339912...f4ed2cf4840bd6535dce17147b9dcce72c989bd1) |
| [#10](https://github.com/minesoil/Argus_Vac_Main_Code/pull/10) | V3.1 field tools, V3.2 tracking and later simulation work | [feature/v31-offline @ f4ed2cf](https://github.com/minesoil/Argus_Vac_Main_Code/tree/f4ed2cf4840bd6535dce17147b9dcce72c989bd1) | [ed6b770](https://github.com/minesoil/Argus_Vac_Main_Code/tree/ed6b7707d4ed5629eac00fc9a90b92dfe7129f33) | [Compare](https://github.com/minesoil/Argus_Vac_Main_Code/compare/f4ed2cf4840bd6535dce17147b9dcce72c989bd1...ed6b7707d4ed5629eac00fc9a90b92dfe7129f33) |
| [#11](https://github.com/minesoil/Argus_Vac_Main_Code/pull/11) | USB disconnect guard and zero-output checks | [work/v31-shadow @ 7fbb548](https://github.com/minesoil/Argus_Vac_Main_Code/tree/7fbb54892f63d98be3de8bc64a8c03e4cd5b8792) | [131f9b8](https://github.com/minesoil/Argus_Vac_Main_Code/tree/131f9b81d0e6f06f30abad943a199a06e61c7aea) | [Compare](https://github.com/minesoil/Argus_Vac_Main_Code/compare/7fbb54892f63d98be3de8bc64a8c03e4cd5b8792...131f9b81d0e6f06f30abad943a199a06e61c7aea) |

The [previous main tree](https://github.com/minesoil/Argus_Vac_Main_Code/tree/4653e036a0bc7e0348e21909a4cf3098a1739831) had 118 paths. All are still present. The [USB guard merge](https://github.com/minesoil/Argus_Vac_Main_Code/commit/2f5ada841adaa84f2df4fc97196d7f9aa51c25ab) retained the 24 December calibration materials. The [simulation merge](https://github.com/minesoil/Argus_Vac_Main_Code/commit/a60029d8d98497e95c13dac833509a44d4a298c3) brought in the [V3.7 study](argus_avoidance/results/2026-12-27-v37/README.md) alongside them.

## Find a file before a change

In an up-to-date code clone, the first command lists remote branches that contain the reviewed guard. The second prints its original source without changing the working tree.

```sh
git branch -r --contains 131f9b81d0e6f06f30abad943a199a06e61c7aea
git show 131f9b81d0e6f06f30abad943a199a06e61c7aea:robot_control/argus_avoidance/argus_avoidance/v33/manual.py
```

## Changes after integration

On 28 December, [9e33b69](https://github.com/minesoil/Argus_Vac_Main_Code/commit/9e33b692c8bd4b34ac3432b2c77daf9d95e7396b) separated offline sweep handling from the transport modules and added input checks before mapping. [d8744a8](https://github.com/minesoil/Argus_Vac_Main_Code/commit/d8744a858861f2d235d1e80ea11bd14d7e0b6f5b) added an optional private sweep export and a synthetic seven-sweep dropout comparison. [c851e18](https://github.com/minesoil/Argus_Vac_Main_Code/commit/c851e184734ab71cfff7fc0ab3811a27d4e63109) added passive diagnostics for the existing feeds.

The [sensor guide](argus_avoidance/PASSIVE-CHECKS.md) explains how to repeat the observations. No running controller files or calibration settings were replaced.

The [first portable check](https://github.com/minesoil/Argus_Vac_Main_Code/tree/9ca4726f355903b4997981197f5f77c5af740ac7/robot_control/argus_avoidance) remains available. The [597-pair LiDAR comparison](https://github.com/minesoil/Argus_Vac_Main_Code/blob/ff3bd1a4b99c30e30fb5af193a2278a7bc2bfcf2/robot_control/argus_avoidance/results/2026-12-28-registration/README.md) and [edge-selection study](https://github.com/minesoil/Argus_Vac_Main_Code/blob/50591c9c56e8d7618cea8d2e179100ef5f8ec92a/robot_control/argus_avoidance/results/2026-12-28-registration/EDGE-STUDY.md) explain why the default matcher stayed in place.

[Manual review history](https://github.com/minesoil/Argus.vac-manual/blob/main/robot_control/INTEGRATION-HISTORY.md) · [Original home handoff](https://github.com/minesoil/Argus.vac-manual/pull/7/changes/532cb7a04753c019237fc4c33837dc17ed95973d) · [Robot setup and checks](argus_avoidance/V33.md)
