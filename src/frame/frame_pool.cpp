#include <vision/frame/frame_pool.hpp>
#include <algorithm>
#include <limits>
#include <mutex>
namespace vision
{
  // 在访问像素之前统一验证尺寸、平面数量、行间隔和内存边界。
  Status validateFrame(const Frame &f)
  {
    auto invalid = [](const char *m)
    { return Status{StatusCode::InvalidArgument, m}; };
    const auto &d = f.desc;
    if (!d.width || !d.height || d.format == PixelFormat::Unknown)
      return invalid("invalid image shape/format");
    size_t planes = d.format == PixelFormat::NV12 ? 2 : 1;
    if (d.planes.size() != planes || f.buffers.empty())
      return invalid("invalid plane count");
    if ((d.format == PixelFormat::NV12 && (d.width % 2 || d.height % 2)) ||
        (d.format == PixelFormat::YUYV && d.width % 2))
      return invalid("subsampled image must have even dimensions");
    for (size_t i = 0; i < planes; ++i)
    {
      const auto &p = d.planes[i];
      if (p.buffer_index >= f.buffers.size() || !f.buffers[p.buffer_index])
        return invalid("missing plane buffer");
      const auto bytes = f.buffers[p.buffer_index]->sizeBytes();
      size_t bpp = (d.format == PixelFormat::RGB8 || d.format == PixelFormat::BGR8) ? 3 : (d.format == PixelFormat::YUYV || d.format == PixelFormat::Z16) ? 2
                                                                                                                                                          : 1;
      size_t rows = i == 1 ? d.height / 2 : d.height;
      if (d.width > std::numeric_limits<size_t>::max() / bpp)
        return invalid("row overflow");
      size_t row = size_t(d.width) * bpp;
      if (p.stride_bytes < row || p.offset_bytes > bytes || p.size_bytes > bytes - p.offset_bytes)
        return invalid("invalid plane stride/range");
      if (rows - 1 > (std::numeric_limits<size_t>::max() - row) / p.stride_bytes ||
          p.size_bytes < (rows - 1) * p.stride_bytes + row)
        return invalid("plane too small");
    }
    if (planes == 2)
    {
      const auto &a = d.planes[0];
      const auto &b = d.planes[1];
      if (a.buffer_index == b.buffer_index && a.offset_bytes < b.offset_bytes + b.size_bytes &&
          b.offset_bytes < a.offset_bytes + a.size_bytes)
        return invalid("overlapping planes");
    }
    return {};
  }
  namespace
  {
    bool sameLayout(const FrameDesc &a, const FrameDesc &b)
    {
      if (a.width != b.width || a.height != b.height || a.format != b.format || a.planes.size() != b.planes.size())
        return false;
      for (size_t i = 0; i < a.planes.size(); ++i)
      {
        const auto &x = a.planes[i];
        const auto &y = b.planes[i];
        if (x.buffer_index != y.buffer_index || x.offset_bytes != y.offset_bytes ||
            x.stride_bytes != y.stride_bytes || x.size_bytes != y.size_bytes)
          return false;
      }
      return true;
    }
  }
  struct FramePool::State
  {
    struct Slot
    {
      FrameDesc desc;
      std::vector<MemoryHandlePtr> buffers;
      bool used = false;
      std::shared_ptr<ICompletion> completion;
    };
    std::mutex mutex;
    std::shared_ptr<IFrameAllocator> allocator;
    FramePoolConfig config;
    std::vector<Slot> slots;
    uint64_t exhausted = 0;
  };
  FramePool::FramePool(std::shared_ptr<IFrameAllocator> a, FramePoolConfig c) : state_(std::make_shared<State>())
  {
    if (!a || !c.capacity)
      throw std::invalid_argument("invalid frame pool configuration");
    state_->allocator = std::move(a);
    state_->config = c;
  }
  Result<WritableFrame> FramePool::acquire(const FrameDesc &d)
  {
    auto s = state_;
    std::lock_guard<std::mutex> lock(s->mutex);
    size_t selected = s->slots.size();
    for (size_t i = 0; i < s->slots.size(); ++i)
    {
      auto &slot = s->slots[i];
      if (!slot.used && (!slot.completion || slot.completion->ready()) && sameLayout(slot.desc, d))
      {
        selected = i;
        break;
      }
    }
    if (selected == s->slots.size())
    {
      // Reconfigure an unused slot; the global hard limit also covers resolution changes.
      for (size_t i = 0; i < s->slots.size(); ++i)
      {
        auto &slot = s->slots[i];
        if (!slot.used && (!slot.completion || slot.completion->ready()))
        {
          selected = i;
          break;
        }
      }
      if (selected == s->slots.size() && s->slots.size() >= s->config.capacity)
      {
        ++s->exhausted;
        return {{StatusCode::ResourceExhausted, "frame pool full"}, {}};
      }
      auto allocation = s->allocator->allocate(d);
      if (!allocation.ok())
        return {allocation.status, {}};
      Frame candidate{d, *allocation.value, {}};
      auto valid = validateFrame(candidate);
      if (!valid.ok())
        return {valid, {}};
      State::Slot slot{d, std::move(*allocation.value), false, {}};
      if (selected == s->slots.size())
        s->slots.push_back(std::move(slot));
      else
        s->slots[selected] = std::move(slot);
    }
    auto *raw = new Frame{d, s->slots[selected].buffers, {}};
    s->slots[selected].used = true;
    auto frame = std::shared_ptr<Frame>(raw, [s, selected](Frame *f)
                                        {
    { std::lock_guard<std::mutex> guard(s->mutex);
      s->slots[selected].completion = f->completion; s->slots[selected].used = false; }
    delete f; });
    return {{}, WritableFrame(std::move(frame))};
  }
  FramePoolStats FramePool::stats() const
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    FramePoolStats result{state_->slots.size(), 0, state_->config.capacity, state_->exhausted};
    for (const auto &slot : state_->slots)
      if (slot.used || (slot.completion && !slot.completion->ready()))
        ++result.in_use;
    return result;
  }
  ComponentDiagnostics FramePool::diagnostics() const
  {
    const auto s = stats();
    ComponentDiagnostics d;
    d.implementation = "frame-pool";
    d.allocated_buffers = s.allocated;
    d.buffers_in_use = s.in_use;
    d.buffer_capacity = s.capacity;
    d.rejected = s.exhausted;
    return d;
  }
}
