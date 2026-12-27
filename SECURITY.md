# Security

## Report a problem privately

**Do not open an issue or a pull request for a security problem.** Both can be read by others before there is a correction.

1. If the [Security tab](https://github.com/xiaprojects/rb-esp/security) of this repository has the button **Report a vulnerability**, use it.
2. If not, write to **info@xiaprojects.com**, with `SECURITY rb-esp` in the subject.

Write what you can of this:

- the version or the commit, and the hardware;
- what somebody could do with it, and from where: internet, the same network, a cable, the unit in their hands;
- the steps to see it, on your own equipment;
- whether it is already known to others, and how you wish to be named, if at all.

Leave out names, registrations, positions, flight logs and working passwords. If one of them is needed, say so first.

## What counts here

- received data (serial, Wi-Fi, Bluetooth) that crashes the instrument or writes in its memory;
- firmware or settings changed by somebody without access to the unit.

- Somebody who holds the unit can read and replace its firmware. That is by design: it is open hardware.

**A wrong, old or missing value that looks valid is a safety problem, not a security problem.** Open an issue at once, with "safety" in
the first line, so that other pilots see it. If somebody could cause it on purpose, report it privately, as above.

Never try a security problem on an aircraft in flight, or on equipment that is not yours.

## Which versions

The latest release, if there is one, and the main branch. Older versions are not corrected: update.

## What happens then

The maintainer confirms the problem with you, corrects it, and publishes the correction together with a description of the problem.
Please wait for that before you write about it. There is no fixed answer time and no reward: this is a small project. If you hear
nothing, write again.
