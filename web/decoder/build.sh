#!/bin/sh
set -eu
cd "$(dirname "$0")"
cc -O3 -DHAVE_STPCPY -I. -o ../ft8rx receiver.c common/monitor.c fft/kiss_fft.c fft/kiss_fftr.c ft8/encode.c ft8/constants.c ft8/crc.c ft8/decode.c ft8/ldpc.c ft8/message.c ft8/text.c -lm
