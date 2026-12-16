# Building c4op

The supported native build environment for this branch is comma four, AGNOS 20.6 and Python 3.12. Build in a separate checkout while the vehicle remains parked. Preserve the current running installation for rollback.

Clone the public op branch over HTTPS.

```sh
git -c filter.lfs.process= -c filter.lfs.smudge=cat -c filter.lfs.required=false clone --branch op --single-branch https://github.com/83066/c4op.git /data/c4op
cd /data/c4op
```

The deployment base had its SCons files stripped. This branch restores those files from the exact source versions listed in tools/c4op/source_pins.json. Dependencies are vendored in the repository. The upstream project dependency lock is uv.lock.

Use --sync-deps to create the checkout virtual environment from uv.lock with uv sync --frozen. The build checks required imports before invoking SCons. Resolve dependency failures with the pinned project configuration and retain the log. AGNOS provides the initial Python 3.12 interpreter.

```sh
/usr/local/venv/bin/python3 tools/c4op/build.py --sync-deps --firmware-only
/data/c4op/.venv/bin/python3 tools/c4op/build.py
```

Build logs and artifact hashes are written under .c4op. The firmware-only target builds panda_h7 from source, including real startup RAM, CPU and FPU self-tests. The full target builds the application's normal minimal SCons targets.

The original snapshot depends on /data/tesla_coexist being present. Installation must record and restore its previous state. Keep EAP coexistence marked unfinished. Model bundles, longitudinal control and vehicle-specific settings need their existing configuration preserved.

Activation and flashing remain pending hardware verification of the rebuilt artifacts. Keep the current /data/openpilot path and its firmware backed up. A clone or a successful compiler exit alone does not establish an installed, working driving system.

## Model downloads through a Mac proxy

The full build fetches missing model resources before compilation and verifies their pinned SHA256. Resource failures are recorded in .c4op/resource-download.log. Use --proxy when the build host needs an HTTP proxy.

127.0.0.1 on the c4 refers to the c4 itself. To use a proxy listening on the Mac at 127.0.0.1:6152, run the following command on the Mac. Replace C4_HOST with the c4's current address. The sample address is from an iPhone hotspot.

```sh
C4_HOST=172.20.10.4
ssh -o ExitOnForwardFailure=yes -R 127.0.0.1:16152:127.0.0.1:6152 "comma@$C4_HOST" \
  'cd /data/c4op && /usr/local/venv/bin/python3 tools/c4op/build.py --sync-deps --proxy http://127.0.0.1:16152'
```

The reverse tunnel binds to the c4 loopback interface and closes when this SSH command exits. Proxy variables apply to the build subprocesses. Existing system proxy settings remain governed by their current configuration.

For offline preparation, the same model objects can be downloaded on a connected machine, verified against their LFS SHA256 and copied into the target checkout's .git/lfs/objects cache. Run lfs.py pull to materialize the verified cached objects before compilation.

## Cache placement

The build places compiler, tinygrad and dependency-download caches under .c4op on /data. AGNOS has a small writable /home overlay. Use the documented entry point so model compilation and dependency extraction have the space available on the data partition.

The build report keeps hardware_installation_verified false until a separate installed-device check has actually completed.

AGNOS provides Clang for native package extensions. The dependency bootstrap selects clang and clang++ when CC/CXX are unset, so Python packages such as spidev can build even when Python's recorded aarch64-linux-gnu-gcc executable is absent. The panda firmware still uses its pinned ARM cross-compiler.

## Delivered build

The full source build at commit b0416043b907dc1d0025346649841891d9585fe8 succeeded on comma four with the frozen dependency environment. See artifacts/c4op/b041604/build.json, build.log and panda_h7.bin.signed for the exact output and hashes.

The uploaded rebuilt firmware is separate from panda/board/obj/panda_h7.bin.signed, which preserves the owner's archived vehicle snapshot. Select an artifact using its recorded source and validation status.

The upstream startup scripts retain their existing environment selection. Align the runtime dependency environment with the checkout virtual environment when installing a source build. Editable dependencies and build outputs can contain absolute paths, so retain the checkout at its build location. Automatic activation and startup-environment integration have not been verified in this delivery.
