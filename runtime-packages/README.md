# Official portable Python packages

These unchanged Python 3.13.17 Windows embeddable ZIPs make the complete project
download usable without installing Python or connecting to the Internet. The
Windows launcher selects the operating system architecture and verifies SHA-256
before extraction. It uses an existing Python 3.10+ installation when available.

Official release and checksum source:
https://www.python.org/downloads/release/python-31317/

Original download URLs:

- https://www.python.org/ftp/python/3.13.17/python-3.13.17-embed-amd64.zip
- https://www.python.org/ftp/python/3.13.17/python-3.13.17-embed-win32.zip
- https://www.python.org/ftp/python/3.13.17/python-3.13.17-embed-arm64.zip

SHA-256:

- amd64: `9e35319bffedab8b36ad44d8f377cb4f1733bcec257a0b6d04d94f01486ddb38`
- win32: `4afd37bc88ed1391209a4c58deb902cd0741a476692412b23d340aff6e9285e7`
- arm64: `7b58787a047b400edbfcb539aa3cdb4e2ed77bf0f22cae42b7c01cedd7dd6614`

The packages include their original Python license. A convenience copy is in
PYTHON-LICENSE.txt. They contain CPython and its standard library, not project
credentials, additional pip packages, or agent tools.

The prepared runtime is stored under the project's ignored `.runtime` directory.
If a package is omitted from a custom distribution and Python is not installed,
the launcher attempts to download the same checksum-verified official package.
