# Steam Audio for X-Ray

Based on Steam Audio 4.8.1. This fork changes how baked probe paths are used
for sound direction and attenuation in X-Ray, fixes probe lookup with overlapping
probes and GPU reflection baking, builds reflection responses on the thread pool,
and adds an API to share a baked probe between batches.

## Pathing changes

Probe centers can add turns that do not correspond to an obstacle. This fork
removes those detours with visibility checks, then moves the remaining points
toward shorter routes while keeping both adjoining segments clear. It includes
the source and listener connections and uses the resulting route for distance,
arrival direction and attenuation.

The default diffraction model applies loss at each bend. Previously, it used
the sum of the bend angles, which could give winding paths too little loss.
Custom deviation callbacks still receive the total angle. The debug callback
shows the resolved route, including its source and listener connections.

Path refinement uses the existing probe graph; it cannot find a route through
an opening the probes do not cover. The baked data format is unchanged.

Routes through different listener probes often pull to the same points, so each
pulled route is refined once per source and the result reused. Points that did
not move on their last visit are skipped until they or a neighbor move. When no
valid probe can be found, the outputs report no route instead of keeping the
previous one.

## Probe lookup

With overlapping probe spheres, the lookup keeps the nearest probes whose sphere
holds the point, up to the influencing-probe limit, instead of the first ones the
tree traversal meets. Pathing also requires the probes to see the point.

The reflection probe lookup leaves out batches without baked reflections (for
example, pathing-only batches), which used to take a share of the weights and
index the wrong arrays.

`iplProbeBatchCopyBakedProbe` copies one probe's baked reflections data (energy
field and parametric reverb) from a probe in another batch, adding the data layer
if the batch has none, so a probe shared by overlapping batches is baked once.

## Reflection simulation

Each source's reflection response is reconstructed and partitioned on the thread
pool instead of serially. The CPU reconstructor's noise is seeded the same in
every instance, so a response does not depend on which thread builds it.

`TripleBuffer` is lock-free and the newest data wins: a commit replaces unread
data. Previously, new data was dropped while older data was unread, which could
leave an idle reader on an old result once the writer stopped writing.

## SSE fix

The non-IPP complex multiply-accumulate routine now uses an unaligned load for
the output buffer, matching its unaligned store. The aligned load could crash
when the buffer started at an 8-byte offset from a 16-byte boundary.

## GPU reflection baking

Radeon Rays reverb batches now test each probe against its own source and listener.
Terminating one ray no longer skips tests for other probes.
Rays that hit within the listener radius stop, matching the CPU backend.

The GPU kernel keeps inactive rays in synchronization and samples bounce choices
per ray. Its histogram now retains arrivals beyond 1.28 seconds, up to the
existing 2.56-second capacity. Plain OpenCL builds on Linux no longer require
Windows-only TrueAudio Next headers.

The Radeon Rays patch (`core/build/radeonrays.patch`) stores BVH node links as
raw integer bits instead of converting them to floats, which lost links in trees
with more than 2^24 nodes. Its OpenCL kernels decode them to match, so the
embedded kernel cache must be generated from the patched kernels.

On Windows, `OpenCL.dll` is delay-loaded. Listing OpenCL devices now fails with
an error when no OpenCL runtime can be loaded, instead of raising an unhandled
delay-load exception.

## Building

Follow the SDK [build instructions](../core/doc/build-instructions.rst).
The Windows build used for X-Ray uses MSVC 14.44, Embree 4.4, PFFFT and
Radeon Rays (`STEAMAUDIO_ENABLE_EMBREE=ON`, `STEAMAUDIO_ENABLE_IPP=OFF`,
`STEAMAUDIO_ENABLE_RADEONRAYS=ON`, `STEAMAUDIO_ENABLE_TRUEAUDIONEXT=OFF`).
Radeon Rays is built as static libraries from the pinned source with
`core/build/radeonrays.patch` applied. The phonon target links `OpenCL.dll` with
`/DELAYLOAD`, so the DLL still loads on systems without an OpenCL driver; check
with `dumpbin /dependents` that it is listed only as a delay-load dependency.

## Tests

From the repository root, using a C++17 compiler:

```sh
cmake -S xray/tests -B build/xray-tests \
  -DSTEAMAUDIO_SOURCE="$PWD" -DCMAKE_BUILD_TYPE=Release
cmake --build build/xray-tests --config Release --parallel 1
ctest --test-dir build/xray-tests -C Release --output-on-failure
```

The tests cover buffer alignment, bend loss, custom callbacks, route visibility
and arrival direction. Assertions stay enabled in Release builds. The alignment
test disables AVX on GCC/Clang x86 builds because AVX can hide the SSE alignment
fault; use the default SSE2 target with MSVC.

Add `-DSTEAMAUDIO_TEST_OPENCL=ON` to run the GPU kernel tests. This requires
OpenCL headers, a loader and a GPU driver. The tests check late arrivals and
independence between probes in a reverb batch.
