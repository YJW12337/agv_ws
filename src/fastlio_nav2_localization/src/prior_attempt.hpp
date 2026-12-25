#pragma once

#include <cstdint>
#include <vector>

namespace prior_localization
{
// New clients prepend [marker, issued_ns, deadline_ns, manual_session] before the
// original sequence / yaw-only sentinels and keyframe IDs. Legacy is unchanged.
struct Attempt
{
  static constexpr std::int64_t marker = -1000000002LL;
  std::int64_t issued{0};
  std::int64_t deadline{0};
  std::int64_t manual_session{0};

  bool read(const std::vector<std::int64_t> & data)
  {
    if (data.size() < 7 || data[1] != marker || data[2] <= 0 ||
      data[3] <= data[2] || data[4] < 0 || (data[4] > 0 && data[4] < data[3]) ||
      data[5] >= -1 || data.back() < 0) return false;
    issued = data[2];
    deadline = data[3];
    manual_session = data[4];
    return true;
  }

  bool expired(std::int64_t now_ns, std::int64_t cancelled_through) const
  {
    return issued <= cancelled_through || now_ns >= deadline;
  }

  bool allowed(bool fixed, bool localized) const
  {
    return !fixed || !localized || manual_session > 0;
  }
};
}  // namespace prior_localization
