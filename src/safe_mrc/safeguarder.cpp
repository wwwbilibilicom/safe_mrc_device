/**************************************************
 * Copyright (c) 2025 Wenbo Li
 * University of Science and Technology of China
 *
 * This file is part of the SafeMRC project.
 * Distributed under the MIT License.
 **************************************************/

#include "safe_mrc_device/safe_mrc/safeguarder.hpp"

#include <chrono>
#include <thread>

namespace safe_mrc {

Safeguarder::Safeguarder(const std::string& port) : port_(port) {
  rs485_serial_ = std::make_unique<RS485Serial>(port_);
  master_rs485_device_collection_ =
      std::make_unique<RS485DeviceCollection>(*rs485_serial_);
  mrc_component_ = std::make_unique<MRCComponent>(*rs485_serial_);
}

void Safeguarder::init_mrcs(const std::vector<MRCType>& mrc_types,
                            const std::vector<uint8_t>& rs485_ids) {
  mrc_component_->init_mrc_devices(mrc_types, rs485_ids);
  register_mrc_device_collection(*mrc_component_);
}

void Safeguarder::register_mrc_device_collection(
    SafeMRCDeviceCollection& device_collection) {
  for (const auto& [id, device] :
       device_collection.get_device_collection().get_devices()) {
    master_rs485_device_collection_->add_device(device);
  }
  sub_mrc_device_collections_.push_back(&device_collection);
}

void Safeguarder::enable_all() {
  for (SafeMRCDeviceCollection* device_collection :
       sub_mrc_device_collections_) {
    device_collection->enable_all();
  }
}

void Safeguarder::disable_all() {
  for (SafeMRCDeviceCollection* device_collection :
       sub_mrc_device_collections_) {
    device_collection->disable_all();
  }
}

void Safeguarder::set_zero_all() {
  for (SafeMRCDeviceCollection* device_collection :
       sub_mrc_device_collections_) {
    device_collection->set_zero_all();
  }
}

void Safeguarder::refresh_all_commands() {
  for (SafeMRCDeviceCollection* device_collection :
       sub_mrc_device_collections_) {
    device_collection->refresh_all();
  }
} // if there are differnet safe mrc groups in the same bus,find all group and refresh all

int Safeguarder::refresh_all_states() {
  int received_count = 0;

  for (SafeMRCDeviceCollection* device_collection : sub_mrc_device_collections_) {
    auto& dev_collection = device_collection->get_device_collection();

    for (const auto& [id, device] : dev_collection.get_devices()) {
      MRCFdkFrame frame;

      // Non-blocking pop: only process valid frames
      if (rs485_serial_->popRxFrame(id, frame, 0)) {
        dev_collection.dispatch_frame_callback(frame);
        received_count++;
      }
    }
  }

  return received_count;
}

void Safeguarder::start_auto_refresh(int refresh_rate_hz) {
  if (auto_refresh_running_.load()) {
    return;  // 已经在运行
  }

  refresh_interval_ = std::chrono::microseconds(1000000 / refresh_rate_hz);
  auto_refresh_running_.store(true);
  auto_refresh_thread_ = std::thread(&Safeguarder::auto_refresh_loop, this);
}

void Safeguarder::stop_auto_refresh() {
  if (!auto_refresh_running_.load()) {
    return;
  }

  auto_refresh_running_.store(false);
  if (auto_refresh_thread_.joinable()) {
    auto_refresh_thread_.join();
  }
}

void Safeguarder::auto_refresh_loop() {
  while (auto_refresh_running_.load()) {
    auto start = std::chrono::steady_clock::now();

    refresh_all_states();

    auto elapsed = std::chrono::steady_clock::now() - start;
    auto sleep_time = refresh_interval_ - elapsed;
    if (sleep_time > std::chrono::microseconds(0)) {
      std::this_thread::sleep_for(sleep_time);
    }
  }
}

Safeguarder::~Safeguarder() {
  stop_auto_refresh();
}

}  // namespace safe_mrc
