# License notice

orb_slam3_fw is licensed under the GNU General Public License v3.0 (`LICENSE`).

The reason is the ORB vocabulary in `orb_vocabulary/` (`ORBvoc.bin`, `ORBvoc.bin.tar.gz`): it is converted from
`ORBvoc.txt`, which is distributed with ORB-SLAM / ORB-SLAM3 under the GPLv3. This project's code is a rewrite for fw
that follows ORB-SLAM3's algorithms and checks its results against fixtures made with the original
(`tests/fixtures/orb_slam3/`); it contains no source files of the original.

Once the vocabulary is no longer shipped in this repository (for example, downloaded from ORB-SLAM3 at build time,
under its own license), the project's license may be reconsidered.

ORB-SLAM3: Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M. M. Montiel, Juan D. Tardós,
https://github.com/UZ-SLAMLab/ORB_SLAM3 (GPLv3).
