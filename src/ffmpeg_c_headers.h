#pragma once

// FFmpeg public headers are C headers without extern "C" guards. Wrapping them
// in a dedicated header keeps the global module fragment limited to
// preprocessor inclusions (required by [module.global.frag] on GCC).
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavformat/avio.h>
#include <libavutil/channel_layout.h>
#include <libavutil/error.h>
#include <libavutil/mem.h>
#include <libavutil/opt.h>
#include <libswresample/swresample.h>
}
