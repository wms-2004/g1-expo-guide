#pragma once

namespace g1_bridge {
// Unitree SDK internal_error.hpp: 3104 = UT_ROBOT_ERR_CLIENT_API_TIMEOUT.
// A missing response is not a server rejection. Permit one recovery only when
// a subsequent ZERO command was acknowledged; repeated faults remain fatal.
class SdkFault {
 public:
  bool recoverable(int result, int zero_result, double now) {
    const bool isolated = now-last_timeout_ > 5.;
    last_timeout_ = now;
    return result==3104 && zero_result==0 && isolated;
  }
 private:
  double last_timeout_=-1e30;
};
}
