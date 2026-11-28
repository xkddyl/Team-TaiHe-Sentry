# Official RMUL2027 Field Recovery

The full arena is not redistributed by this repository.

`scripts/fetch_remote_assets.sh` downloads:

`hxyulin/rm-map-tools@rm2027-assets-20261015/rm2027-simulators.zip`

and verifies the release's published SHA-256. It extracts only
`rmul2027-3v3/rm_map_equipment` into:

```text
${SENTRY_ASSET_ROOT}/field/raw/simulators/rmul2027-3v3/
```

The small `rmul2027_arena.usda` wrapper in this directory is project
integration code and uses a relative reference to that downloaded model.
