# SXX Windows Release v1.0.1

This release changes the Windows delivery format to verified 7-Zip multi-volume archives.

## Install

1. Download every `GuavaDefectInspector-Windows-x64.7z.00x` volume and `SHA256SUMS.txt`.
2. Keep all numbered volumes in the same folder.
3. Open `GuavaDefectInspector-Windows-x64.7z.001` with 7-Zip and extract it. Do not try to extract a volume other than `.001` by itself.
4. In the extracted application folder, run `GuavaDefectInspector.exe`.
5. Keep the EXE, DLL files, and subfolders together. This is a PyInstaller onedir application, not a standalone single-file EXE.

The CI workflow tests the multi-volume archive, extracts it again, checks that the EXE is present, and performs a packaged GUI startup smoke test before publishing.
