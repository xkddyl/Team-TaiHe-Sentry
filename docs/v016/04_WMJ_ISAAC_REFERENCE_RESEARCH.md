# WMJ `ISAAC-RM` Reference Research

## Identity

- URL: `https://github.com/Awaker1/ISAAC-RM`
- Branch: `main`
- Commit: `9c70d1cc1fdd6eb71db53ade13172d1b5790a778`
- Tag: `v1.0.0`
- License: GPL-3.0.
- Public GitHub content: `README.md` and `LICENSE` only.

## Public material reviewed

- Repository README.
- RoboMaster forum announcement:
  `https://bbs.robomaster.com/article/54147?source=5`.
- Linked Feishu documentation entry, which is external to Git and cannot be
  treated as a reproducible archived source without a downloadable export.

## Findings and limits

- The public GitHub repository does not contain the actual Isaac Sim source
  referenced by the documentation.
- The notice requires permission for non-commercial reuse and places final
  interpretation with the WMJ team.
- Because the code is GPL-3.0 and the implementation is not present in Git, it
  is unsuitable for direct code transfer into the current project.
- No code, model, or USD asset from WMJ was copied or imported.

Conceptual lessons are limited to:

- keep a separate simulator/runtime entry;
- preserve reproducible project assets and documentation;
- expose simulation logs and test entry points rather than a monolithic demo.

The actual WMJ implementation and API compatibility remain `NOT_VERIFIED`.
