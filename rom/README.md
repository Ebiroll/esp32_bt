This file was created to import the ESP32 ROM functions as labels with the SymbolImportScript in Ghidra

A quick regex to reformat the [ESP32 ld data](https://github.com/espressif/esp-idf/tree/master/components/esp_rom/esp32/ld) into the format expected by script

Replace `/[PROVIDE \(]*([^\s=]+)[\s=]+([^\s);]*).*/g` -> `$1 $2 l`

This is tester with ghidra 12 but add rom in overlay rom

## ESP32 v3 comparison

The local QEMU PRO CPU image esp32-v3-rom.bin matched all 407,343 bytes
covered by the file-backed IROM segments of esp32_rev300_rom.elf. The
APP CPU image differed at 102 covered byte positions. Bytes outside the
ELF ranges were not checked. Of 1,833 function entries with a rom:
prefix in the supplied export, 1,832 have an ELF symbol at that address.
The exception was __gcc_bcmp at 0x40064a70. Matching addresses do not
validate the exported spelling or RAM labels. Some names lost a leading
character during conversion.

| ELF symbol | Address |
| --- | --- |
| ea_prog_timer | 0x40014f88 |
| r_ea_elt_insert | 0x400152a8 |
| r_ea_time_get_slot_rounded | 0x400158d4 |

The ESP-IDF 5.5.3 clap firmware called a linked IRAM implementation
of r_ea_elt_insert at 0x400878d8. Check the application ELF for overrides
before setting breakpoints at ROM addresses.
