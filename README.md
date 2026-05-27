# PAKT Project Website

Static project page for the double-blind PAKT submission.

## Run Locally

The website is a static artifact. It includes the paper PDF and a web-optimized
H.264/AAC MP4 video in `resources/` and does not require `npm install`.

Ubuntu:

```bash
sudo apt update
sudo apt install -y nodejs npm
cd pakt-website
npm run dev
```

macOS:

```bash
# Install Node.js LTS first if `node --version` is not available.
cd pakt-website
npm run dev
```

Windows PowerShell:

```powershell
# Install Node.js LTS first if `node --version` is not available.
cd pakt-website
npm run dev
```

Then open:

```text
http://127.0.0.1:5173/
```

The interactive demos implement a 2D two-joint planar-arm analogue of the paper's controller equations:

- admittance controller
- critically damped third-order reference generator
- C1-C5 impedance/controller variants listed in the paper
