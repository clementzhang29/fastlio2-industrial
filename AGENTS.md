# Developing OTIS FAST-LIO2

Use Python 3.10+ and start with `python3 bootstrap.py detect --json`. For a checkout, use `python3 bootstrap.py test --json` to verify the pose gate, historical sample calculations and cabinet simulator. The final stdout line is the result object. Logs go to stderr. A failed step includes a nonzero exit status and a `failure.step` field.

For an unfamiliar site symptom, look up the [field case index](docs/field-notes/case-index.json). Cite the matching case and evidence type in the diagnosis. Verify the active revision, source timestamps and map identity before carrying forward a historical conclusion. [Field notes](docs/field-notes/README.md)

On a compatible Ubuntu 22.04 target, use `setup --build-ros` for a local build against pinned sources. Add `--install-apt` when the operator authorizes OS package installation. Use `--workspace` for a dedicated development workspace. Review [the deployment guide](docs/deployment.md) for command examples and build outputs.

Use `python3 bootstrap.py diagnose --json` on a built workspace to inspect the types and publisher counts of the expected ROS topics. Use source stamps and independent reference measurements when reviewing localization quality.

`webui` opens the historical cabinet simulator on localhost. `engineering/flight-script-reference` contains a historical device snapshot for source review. Aircraft-specific settings and the deployed cabinet protocol must be verified separately before any physical integration. Treat bench and software test results as distinct from aircraft or elevator acceptance.
