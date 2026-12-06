#include <gtest/gtest.h>

#include "benchpilot_zone_lock/zone_table.hpp"

using benchpilot_zone_lock::ZoneTable;

TEST(ZoneTable, FreeZoneIsGranted)
{
  ZoneTable t;
  auto a = t.acquire("ot2_zone", "arm");
  EXPECT_TRUE(a.granted);
  EXPECT_EQ(a.holder, "arm");
  EXPECT_TRUE(a.changed);
  EXPECT_EQ(a.seq, 1u);
}

TEST(ZoneTable, SecondOwnerIsRefusedNotQueued)
{
  ZoneTable t;
  t.acquire("ot2_zone", "ot2");
  auto a = t.acquire("ot2_zone", "arm");
  EXPECT_FALSE(a.granted);
  EXPECT_EQ(a.holder, "ot2");
  EXPECT_FALSE(a.changed);
  // releasing the refused owner's (non-existent) hold changes nothing
  auto r = t.release("ot2_zone", "arm");
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(r.holder, "ot2");
}

TEST(ZoneTable, AcquireTwiceBySameOwnerIsGrantedOnce)
{
  ZoneTable t;
  t.acquire("ot2_zone", "arm");
  auto a = t.acquire("ot2_zone", "arm");
  EXPECT_TRUE(a.granted);
  EXPECT_FALSE(a.changed);
  EXPECT_EQ(a.seq, 1u);
}

TEST(ZoneTable, ReleaseFreesTheZoneForTheOther)
{
  ZoneTable t;
  t.acquire("ot2_zone", "arm");
  auto r = t.release("ot2_zone", "arm");
  EXPECT_TRUE(r.changed);
  EXPECT_EQ(r.holder, "");
  EXPECT_EQ(r.seq, 2u);
  EXPECT_TRUE(t.acquire("ot2_zone", "ot2").granted);
}

TEST(ZoneTable, ZonesAreIndependent)
{
  ZoneTable t;
  t.acquire("ot2_zone", "arm");
  EXPECT_TRUE(t.acquire("reader_zone", "reader").granted);
  EXPECT_EQ(t.query("ot2_zone").holder, "arm");
}
