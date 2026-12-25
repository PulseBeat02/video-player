[![Build](https://github.com/PulseBeat02/video-player/actions/workflows/build.yml/badge.svg)](https://github.com/PulseBeat02/video-player/actions)

# Why are you seeing this
Why would you use a 19-year-old's video player when VLC and mpv exists...

good luck :)

## Tests
`cmake --build build && ctest --test-dir build --output-on-failure`. The tests need no display or audio device; the
OpenAL tests use the `null` driver and skip themselves when there is none. Configure with
`-DPULSE_SANITIZERS=address,undefined` (or `thread`) to run them under a sanitizer.