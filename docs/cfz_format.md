# CFZ (CFL3) archive format

Reader: `Engine\tools\cfz.py`. Verified on `Components.cfz` (135 files, all sizes match the index).

```
"CFL3"
u32 indexOffset, u32 indexUncompressedSize
data entries, back to back:   u32 csize, u32 usize, zlib stream of (csize-4) bytes
at indexOffset:               u32 1, u32 csize, u32 usize, zlib stream of (csize-4) bytes
trailer:                      u32 (unknown), "3CFL"
```

- `csize` counts the 4-byte `usize` field, so the stream is `csize-4` bytes.
- Streams have a 2-byte zlib header but no Adler-32 trailer, so inflate them as raw deflate after skipping the header.
- The index inflates to records of `u32 usize, u32 entryOffset, u32 flag (=1), u16 nameLen, name` (backslash paths).
- Each component `.txt` is `key = value` text. `dir` and `model` locate `Components\<dir>\<model>` (the `.gmf`), and `base` names the engine class (`SpinMotor`, `Weapon`, `Wheel`, and so on).
- Style variants live in `Components\Styles\*.txt` and are referenced from a base entry's `styles =` line (`master =` points back).

`RA2.cfz` (62 KB) uses the same container and has not been examined yet.
