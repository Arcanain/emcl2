// SPDX-FileCopyrightText: 2026 Arcanain
// SPDX-License-Identifier: LGPL-3.0-or-later

#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "emcl2/UpdateGate.h"
#include "test_utils.hpp"

using emcl2::UpdateGate;

// CSV（test/test_data/<関数名>.csv）で関数ごとにテストする
TEST(UpdateGateCsv, AllFunctions)
{
	std::vector<test_utils::FuncTest> tests = {
	  {"needsUpdate",
	   {"min_d", "min_a", "has_last", "last_x", "last_y", "last_t", "x", "y", "t"},
	   {"expected"},
	   [](const std::map<std::string, double> & r) {
		   UpdateGate gate(r.at("min_d"), r.at("min_a"));
		   if (r.at("has_last") > 0.5) {
			   gate.markUpdated(r.at("last_x"), r.at("last_y"), r.at("last_t"));
		   }
		   const bool ret = gate.needsUpdate(r.at("x"), r.at("y"), r.at("t"));
		   return std::vector<double>{ret ? 1.0 : 0.0};
	   }},
	  {"normalizeAngle",
	   {"input"},
	   {"expected"},
	   [](const std::map<std::string, double> & r) {
		   return std::vector<double>{UpdateGate::normalizeAngle(r.at("input"))};
	   }},
	};
	test_utils::runCsvTests(tests, 1e-6);
}

// 状態の変化（markUpdated・requestUpdate）は順番が大事なので、CSV ではなく手順で確かめる
TEST(UpdateGate, StopsAfterMarkUpdatedAndRestartsOnRequest)
{
	UpdateGate gate(0.02, 0.02);
	EXPECT_TRUE(gate.needsUpdate(1.0, 2.0, 0.5));   // 初回は必ず更新
	gate.markUpdated(1.0, 2.0, 0.5);
	EXPECT_FALSE(gate.needsUpdate(1.0, 2.0, 0.5));  // 止まっていれば更新しない
	gate.requestUpdate();
	EXPECT_TRUE(gate.needsUpdate(1.0, 2.0, 0.5));   // /initialpose のあとは必ず更新
}

TEST(UpdateGate, SmallStepsAccumulateUntilThreshold)
{
	UpdateGate gate(0.02, 0.02);
	gate.markUpdated(0.0, 0.0, 0.0);
	EXPECT_FALSE(gate.needsUpdate(0.01, 0.0, 0.0));  // 前回の「更新した位置」から測る
	EXPECT_FALSE(gate.needsUpdate(0.02, 0.0, 0.0));
	EXPECT_TRUE(gate.needsUpdate(0.03, 0.0, 0.0));
}
