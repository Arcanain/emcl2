// SPDX-FileCopyrightText: 2026 Arcanain
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef EMCL2__UPDATEGATE_H_
#define EMCL2__UPDATEGATE_H_

namespace emcl2
{
// 前回 sensorUpdate したときのオドメトリの姿勢から、十分に動いたかを判定する（ROS に依存しない）。
// min_d・min_a が両方 0 以下のときは、常に更新する（今までと同じ動き）。
class UpdateGate
{
      public:
	UpdateGate(double min_d, double min_a);

	bool needsUpdate(double x, double y, double t) const;
	void markUpdated(double x, double y, double t);
	void requestUpdate(void);

	static double normalizeAngle(double a);

      private:
	double min_d_;
	double min_a_;
	bool has_last_;
	double last_x_;
	double last_y_;
	double last_t_;
};

}  // namespace emcl2

#endif	// EMCL2__UPDATEGATE_H_
