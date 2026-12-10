# SXX v1.0.0 release validation

This release is built by GitHub Actions from the main branch. The pipeline runs the unit tests, checks Python undefined-name errors, builds the Windows x64 one-folder application, performs an offscreen startup smoke test against the packaged executable, uploads the build artifact, splits oversized ZIP files into GitHub-compatible assets, and publishes the v1.0.0 Release.

The release ZIP is split into numbered `.partNNN` files. Download all parts into one directory and join them in filename order using the PowerShell command shown in the GitHub Release description.
