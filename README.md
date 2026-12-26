# radpm

Lightweight Vulkan implicit layer + DPM daemon (`radpmd`) for AMD Navi (RDNA 1–4) GPUs on Linux.

## Build & Install

```bash
cd radpm
make
sudo make install
sudo systemctl daemon-reload
sudo systemctl enable --now radpmd.service
```

Installed paths:
- `/usr/local/bin/radpmd`
- `/usr/local/lib/libVkLayer_radpm.so`
- `/usr/share/vulkan/implicit_layer.d/VkLayer_radpm.json`
- `/etc/systemd/system/radpmd.service`

## Launching Games

Enable the Vulkan layer with `RADPM_ENABLE=1`:

```bash
RADPM_ENABLE=1 <command>
```

For **Steam** launch options:

```bash
RADPM_ENABLE=1 %command%
```

To force-disable the layer even if `RADPM_ENABLE=1` is exported globally:

```bash
RADPM_DISABLE=1 <command>
```

### Optional Environment Variables (Layer & Daemon)

| Variable | Default | Description |
| :--- | :--- | :--- |
| `RADPM_ENABLE` | *(unset)* | Set to `1` to enable the Vulkan implicit layer. |
| `RADPM_DISABLE` | *(unset)* | Set to `1` to force-disable the layer. |
| `RADPM_SHM` | `/radpm_shm_v1` | POSIX shared memory name. |
| `RADPM_SOCK` | `/tmp/radpm.sock` | Unix datagram socket path for threshold kicks. |

## Monitoring & Testing

Watch daemon decisions and SMC updates:

```bash
journalctl -fu radpmd
```

Test without writing to sysfs:

```bash
./radpmd --dry-run
```
