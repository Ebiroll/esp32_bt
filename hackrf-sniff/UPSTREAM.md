# BTLE host integration

Based on [JiaoXianjun/BTLE host at 8540186](https://github.com/JiaoXianjun/BTLE/tree/85401861e8f4b04b90cbaa0394c0f9d45ed02f18/host).
This directory corresponds to upstream host. It retains the local brf_adv_pdu
files, common.h and the local LL parser edits. The upstream advertiser
address helper and NDJSON support are included. CMake selects C11 because
the existing bool typedef conflicts with the C23 keyword.

From this directory, with libhackrf installed, build using

```sh
cmake -S . -B build -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build build
```

See the [Python CLI documentation](python/btle_cli/README.md).
