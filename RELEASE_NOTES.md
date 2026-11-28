# V015.3 Development Handoff

Release tag: `v015.3-handoff.2`.

This is a development handoff and pre-release. It is not a stable release.

The repository preserves V015.3 source, configurations, reports, persistent
engineering memory, unresolved tasks, failure evidence and recovery tooling.

The release provides:

- portable V015.3 project;
- formal acceptance evidence and videos;
- reviewed robot runtime USD layers;
- OpenCalib compatibility data under Apache-2.0;
- V013 to V015.3 historical source/report archive;
- verified runtime log archive.

Handoff.2 corrects upstream USD references so recovered layers resolve through
the recovered asset root instead of any original-host absolute path. The
archive carries a machine-readable runtime reference audit and the recovery
run verifies it before passing disaster-recovery gates.

The full RMUL2027 field is obtained from the official public
`hxyulin/rm-map-tools@rm2027-assets-20261015` release. Reviewed robot CAD/STL
source material is obtained from the existing private
`xkddyl/sentry-simulation-assets` repository. Vendor hardware documents and
unapproved third-party content are not uploaded.

Current technical classification remains partial acceptance. Coverage,
timestamp matching, camera throughput, timeout-stop and independent dynamic
pixel accuracy remain open or blocked.

Recovery:

```bash
git clone https://github.com/xkddyl/Team-TaiHe-Sentry.git
cd Team-TaiHe-Sentry
./BOOTSTRAP.sh --download-assets
```
