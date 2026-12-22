# <img src="docs/assets/femu.svg" width="128" alt="femu">

femu runs boot firmware on a model of the board it was built for. Run the
vendor ROM and your own build on the same hardware model, then compare what
they wrote to the chipset. You can do this before you flash the board.

A firmware bug can show up long after boot. On a Framework Laptop 16, one
firmware build restored the wrong pins on wake. Linux lost the touchpad.
The [resume test](tests/linux/README.md#framework-16-s0i3) reproduces the
same Linux error (`-121`) with that ROM. With the fix, Linux has to report
a new touch and read the SSD after each of two wakeups.

## Try it without a firmware image

With stable Rust, Bash and GNU binutils for x86, run:

```sh
cargo build --release
bash tests/boot.sh
```

The script assembles a small ROM, runs it from the ThinkPad X60 reset
vector and checks that it writes `OK` to the serial port. Success is silent.

## Go further

- [Trace a ROM and compare two builds](docs/running.md), including what the model assumes.
- [Boot an X60 from reset to Linux userspace](tests/linux/README.md#native-ahci-and-an-ext2-root) with an ext2 root on SATA.
- [Test the Framework 16](docs/framework-16.md) or the [ThinkPad T480 embedded controller](docs/t480-ec.md).
- [Model a device or add a board](docs/architecture.md).
