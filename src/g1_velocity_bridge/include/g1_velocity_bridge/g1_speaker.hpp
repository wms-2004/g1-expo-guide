#pragma once

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace g1_velocity_bridge {

class G1Speaker {
 public:
  G1Speaker(std::string interface, std::string app)
      : interface_(std::move(interface)), app_(std::move(app)) {}

  void prepare() {
    if (!client_) {
      unitree::robot::ChannelFactory::Instance()->Init(0, interface_);
      auto client = std::make_unique<AudioClient>();
      client->Init();
      client->SetTimeout(.5f);
      client_ = std::move(client);
    }
    uint8_t volume = 0;
    const auto status = client_->GetVolume(volume);
    if (status != 0) throw std::runtime_error("G1 audio service returned " + std::to_string(status));
    if (volume == 0) throw std::runtime_error("G1 speaker volume is zero; raise robot volume before playback");
  }

  void write(const std::string& id, const std::vector<uint8_t>& pcm) {
    const auto status = client_->PlayStream(app_, id, pcm);
    if (status != 0) throw std::runtime_error("G1 audio SDK returned " + std::to_string(status));
  }

  void stop() {
    if (!client_) return;
    const auto status = client_->stop_stream(app_);
    if (status != 0) throw std::runtime_error("G1 audio stop returned " + std::to_string(status));
  }

 private:
  class AudioClient : public unitree::robot::g1::AudioClient {
   public:
    int32_t stop_stream(const std::string& app) {
      unitree::robot::g1::PlayStopParameter parameter;
      parameter.app_name = app;
      std::string result;
      return Call(unitree::robot::g1::ROBOT_API_ID_AUDIO_STOP_PLAY,
                  unitree::common::ToJsonString(parameter), result);
    }
  };

  std::string interface_, app_;
  std::unique_ptr<AudioClient> client_;
};

}  // namespace g1_velocity_bridge
