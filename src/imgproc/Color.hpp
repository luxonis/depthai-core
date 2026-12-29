#pragma once

#include <initializer_list>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class ChromaOrder : int { UV = 0, VU = 1 };
enum class ChannelOrder : int { BGR = 0, RGB = 1 };

void yuv420spToBgr(const ConstImageView& y,
                   const ConstImageView& uv,
                   std::initializer_list<ImageView> dst,
                   ChromaOrder chroma = ChromaOrder::UV,
                   ChannelOrder order = ChannelOrder::BGR);
void yuv420spFullRangeToBgr(const ConstImageView& y, const ConstImageView& uv, const ImageView& dst, ChannelOrder order = ChannelOrder::BGR);
void yuv420pToBgr(
    const ConstImageView& y, const ConstImageView& u, const ConstImageView& v, std::initializer_list<ImageView> dst, ChannelOrder order = ChannelOrder::BGR);
void yuyvToBgr(const ConstImageView& src, std::initializer_list<ImageView> dst, ChannelOrder order = ChannelOrder::BGR);

void bgrToYuv420sp(std::initializer_list<ConstImageView> src,
                   const ImageView& y,
                   const ImageView& uv,
                   ChromaOrder chroma = ChromaOrder::UV,
                   ChannelOrder order = ChannelOrder::BGR);
void bgrToYuv420p(
    std::initializer_list<ConstImageView> src, const ImageView& y, const ImageView& u, const ImageView& v, ChannelOrder order = ChannelOrder::BGR);
void bgrToYuyv(const ConstImageView& src, const ImageView& dst);

void bgrToGray(const ConstImageView& src, const ImageView& dst, ChannelOrder order = ChannelOrder::BGR);
void planarToGray(const ConstImageView& c0, const ConstImageView& c1, const ConstImageView& c2, const ImageView& dst, ChannelOrder order = ChannelOrder::BGR);

void moveChannels(const ConstImageView* src, int srcCount, const ImageView* dst, int dstCount, const int* map);
void copy(const ConstImageView& src, const ImageView& dst);
void flipVertical(const ConstImageView& src, const ImageView& dst);
void swapRb(const ConstImageView& src, const ImageView& dst);
void split(const ConstImageView& src, std::initializer_list<ImageView> dst);
void merge(std::initializer_list<ConstImageView> src, const ImageView& dst);
void dropAlpha(const ConstImageView& src, const ImageView& dst);
void grayToBgr(const ConstImageView& src, const ImageView& dst);
}  // namespace imgproc
}  // namespace dai
