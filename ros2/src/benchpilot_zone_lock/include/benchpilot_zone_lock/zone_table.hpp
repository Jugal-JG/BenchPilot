// The zone-lock rules, with no ROS in them, so they can be unit tested.
//
// A "zone" is a shared working space, e.g. the OT-2's deck and the air above it.
// At most one owner ("arm" or "ot2") may hold a zone. Whoever asks second is
// refused straight away (never made to wait), exactly like BenchPilot's Python
// ZoneLock (benchpilot/drivers/world.py), which this replaces when the workcell
// runs under ROS 2.
#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <string>

namespace benchpilot_zone_lock
{

struct ZoneAnswer
{
  bool granted;
  std::string holder;  // empty = nobody
  std::uint64_t seq;   // goes up by one every time the holder changes
  bool changed;        // true if this call changed the holder
};

class ZoneTable
{
public:
  // Take the zone. Granted if nobody holds it or `owner` already does.
  ZoneAnswer acquire(const std::string & zone, const std::string & owner)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    Entry & e = zones_[zone];
    if (e.holder.empty() || e.holder == owner) {
      const bool changed = e.holder.empty();
      if (changed) {
        e.holder = owner;
        ++e.seq;
      }
      return {true, e.holder, e.seq, changed};
    }
    return {false, e.holder, e.seq, false};
  }

  // Give the zone back. Does nothing if `owner` does not hold it.
  ZoneAnswer release(const std::string & zone, const std::string & owner)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    Entry & e = zones_[zone];
    bool changed = false;
    if (!e.holder.empty() && e.holder == owner) {
      e.holder.clear();
      ++e.seq;
      changed = true;
    }
    return {true, e.holder, e.seq, changed};
  }

  ZoneAnswer query(const std::string & zone)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    Entry & e = zones_[zone];
    return {true, e.holder, e.seq, false};
  }

private:
  struct Entry
  {
    std::string holder;
    std::uint64_t seq = 0;
  };
  std::mutex mutex_;
  std::map<std::string, Entry> zones_;
};

}  // namespace benchpilot_zone_lock
