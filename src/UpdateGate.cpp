// SPDX-FileCopyrightText: 2026 Arcanain
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "emcl2/UpdateGate.h"

#include <cmath>

namespace emcl2
{
UpdateGate::UpdateGate(double min_d, double min_a)
: min_d_(min_d), min_a_(min_a), has_last_(false), last_x_(0.0), last_y_(0.0), last_t_(0.0)
{
}

bool UpdateGate::needsUpdate(double x, double y, double t) const
{
	if (!has_last_) {
		return true;
	}
	if (min_d_ <= 0.0 && min_a_ <= 0.0) {
		return true;
	}

	const double d = std::hypot(x - last_x_, y - last_y_);
	const double a = std::fabs(normalizeAngle(t - last_t_));
	return (d > min_d_) || (a > min_a_);
}

void UpdateGate::markUpdated(double x, double y, double t)
{
	last_x_ = x;
	last_y_ = y;
	last_t_ = t;
	has_last_ = true;
}

void UpdateGate::requestUpdate(void) { has_last_ = false; }

double UpdateGate::normalizeAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

}  // namespace emcl2
