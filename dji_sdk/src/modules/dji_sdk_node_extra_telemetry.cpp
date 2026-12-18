/** @file dji_sdk_node_extra_telemetry.cpp
 *
 *  @brief
 *  On-demand M600 Pro telemetry items that stock OSDK 3.8.1 has no table entry
 *  for. Nothing is requested from the FC unless the user selects topics,
 *  through the ~extra_telemetry_topics parameter or the
 *  dji_sdk/set_extra_telemetry service, so the UART only carries what was
 *  asked for. All selected items share package PACKAGE_ID_EXTRA (the FC's
 *  fifth and last package), hence one rate per selection.
 *
 *  Values are published raw, 1:1 with the OSDK structs: many fields are not
 *  fully identified yet (OSDK_TELEMETRY_FIELDS.md in dji-m600-pro).
 */

#include <dji_sdk/dji_sdk_node.h>
#include <dji_sdk/BaroPressTemp.h>
#include <dji_sdk/Float32Stamped.h>
#include <dji_sdk/GPSDataExt.h>
#include <dji_sdk/GPSDataWithLevel.h>
#include <dji_sdk/GPSHeightWithFlag.h>
#include <dji_sdk/GyroAcc.h>
#include <dji_sdk/GyroBias.h>
#include <dji_sdk/ImuHighFreq.h>
#include <dji_sdk/MagCalied.h>
#include <dji_sdk/NaviPos.h>
#include <dji_sdk/RTKRaw.h>
#include <dji_sdk/UInt16Stamped.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <sstream>

namespace
{
const int PACKAGE_LIMIT_BYTES       = 200;
const int TIMESTAMP_BYTES           = sizeof(Telemetry::TimeStamp);
const int MAX_PACKAGE_PAYLOAD_BYTES = PACKAGE_LIMIT_BYTES - TIMESTAMP_BYTES;
const int OPEN_HEADER_BYTES         = 12;
const int CMD_SET_AND_ID_BYTES      = 2;
const int PACKAGE_ID_BYTES          = 1;
const int CRC32_BYTES               = 4;
const int FRAME_OVERHEAD_BYTES =
  OPEN_HEADER_BYTES + CMD_SET_AND_ID_BYTES + PACKAGE_ID_BYTES + TIMESTAMP_BYTES + CRC32_BYTES;
const int VALID_FREQUENCIES[] = {1, 5, 10, 50, 100, 200, 400};

geometry_msgs::Vector3 toVector3(const Telemetry::Vector3f& v)
{
  geometry_msgs::Vector3 out;
  out.x = v.x;
  out.y = v.y;
  out.z = v.z;
  return out;
}

dji_sdk::Float32Stamped toMsg(float32_t raw)
{
  dji_sdk::Float32Stamped msg;
  msg.data = raw;
  return msg;
}

dji_sdk::UInt8Stamped toMsg(uint8_t raw)
{
  dji_sdk::UInt8Stamped msg;
  msg.data = raw;
  return msg;
}

dji_sdk::UInt16Stamped toMsg(uint16_t raw)
{
  dji_sdk::UInt16Stamped msg;
  msg.data = raw;
  return msg;
}

dji_sdk::UInt32Stamped toMsg(uint32_t raw)
{
  dji_sdk::UInt32Stamped msg;
  msg.data = raw;
  return msg;
}

dji_sdk::ImuHighFreq toMsg(const Telemetry::ImuHighFreq& raw)
{
  dji_sdk::ImuHighFreq msg;
  msg.q0        = raw.q.q0;
  msg.q1        = raw.q.q1;
  msg.q2        = raw.q.q2;
  msg.q3        = raw.q.q3;
  msg.rate      = toVector3(raw.rate);
  msg.reserved0 = raw.reserved0;
  msg.reserved1 = raw.reserved1;
  msg.aux       = raw.aux;
  msg.counter0  = raw.counter0;
  msg.counter1  = raw.counter1;
  msg.counter2  = raw.counter2;
  return msg;
}

dji_sdk::GyroAcc toMsg(const Telemetry::GyroAcc& raw)
{
  dji_sdk::GyroAcc msg;
  msg.gyro = toVector3(raw.gyro);
  msg.acc  = toVector3(raw.acc);
  msg.aux0 = raw.aux0;
  msg.aux1 = raw.aux1;
  msg.aux2 = raw.aux2;
  return msg;
}

dji_sdk::GyroBias toMsg(const Telemetry::GyroBias& raw)
{
  dji_sdk::GyroBias msg;
  msg.bias   = toVector3(raw.bias);
  msg.status = raw.status;
  return msg;
}

dji_sdk::BaroPressTemp toMsg(const Telemetry::BaroPressTemp& raw)
{
  dji_sdk::BaroPressTemp msg;
  msg.pressure_filtered = raw.pressure_filtered;
  msg.temperature_c     = raw.temperature_c;
  msg.counter           = raw.counter;
  msg.status            = raw.status;
  return msg;
}

dji_sdk::MagCalied toMsg(const Telemetry::MagCalied& raw)
{
  dji_sdk::MagCalied msg;
  msg.x       = raw.x;
  msg.y       = raw.y;
  msg.z       = raw.z;
  msg.derived = raw.derived;
  msg.cal0    = raw.cal0;
  msg.cal1    = raw.cal1;
  return msg;
}

dji_sdk::NaviPos toMsg(const Telemetry::NaviPos& raw)
{
  dji_sdk::NaviPos msg;
  msg.x  = raw.x;
  msg.y  = raw.y;
  msg.z  = raw.z;
  msg.r0 = raw.r0;
  msg.r1 = raw.r1;
  return msg;
}

dji_sdk::GPSDataExt toMsg(const Telemetry::GpsDataExt& raw)
{
  dji_sdk::GPSDataExt msg;
  msg.date         = raw.time.date;
  msg.time         = raw.time.time;
  msg.longitude    = raw.longitude;
  msg.latitude     = raw.latitude;
  msg.HFSL         = raw.HFSL;
  msg.velocity_ned = toVector3(raw.velocityNED);
  std::copy(raw.accuracy, raw.accuracy + 6, msg.accuracy.begin());
  std::copy(raw.reserved, raw.reserved + 16, msg.reserved.begin());
  return msg;
}

dji_sdk::GPSDataWithLevel toMsg(const Telemetry::GpsDataWithLevel& raw)
{
  dji_sdk::GPSDataWithLevel msg;
  msg.date         = raw.time.date;
  msg.time         = raw.time.time;
  msg.longitude    = raw.longitude;
  msg.latitude     = raw.latitude;
  msg.HFSL         = raw.HFSL;
  msg.velocity_ned = toVector3(raw.velocityNED);
  std::copy(raw.level, raw.level + 4, msg.level.begin());
  return msg;
}

dji_sdk::GPSHeightWithFlag toMsg(const Telemetry::GpsHeightWithFlag& raw)
{
  dji_sdk::GPSHeightWithFlag msg;
  msg.flag     = raw.flag;
  msg.height_m = raw.height_m;
  return msg;
}

dji_sdk::RTKRaw toMsg(const Telemetry::RtkRaw& raw)
{
  dji_sdk::RTKRaw msg;
  std::copy(raw.bytes, raw.bytes + 80, msg.bytes.begin());
  return msg;
}

template <Telemetry::TopicName T>
struct ExtraTopicIO
{
  typedef typename Telemetry::TypeMap<T>::type Raw;
  typedef decltype(toMsg(Raw())) Msg;

  static ros::Publisher advertise(ros::NodeHandle& nh, const std::string& ros_topic)
  {
    return nh.advertise<Msg>(ros_topic, 10);
  }

  static void publish(Vehicle* vehicle, const ros::Time& stamp, const ros::Publisher& pub)
  {
    Msg msg          = toMsg(vehicle->subscribe->getValue<T>());
    msg.header.stamp = stamp;
    pub.publish(msg);
  }
};

struct ExtraTopic
{
  const char*          name;
  Telemetry::TopicName topic;
  ros::Publisher (*advertise)(ros::NodeHandle&, const std::string&);
  void (*publish)(Vehicle*, const ros::Time&, const ros::Publisher&);
};

#define EXTRA_TOPIC(N)                                                                   \
  {                                                                                      \
    #N, Telemetry::TOPIC_##N, &ExtraTopicIO<Telemetry::TOPIC_##N>::advertise,            \
      &ExtraTopicIO<Telemetry::TOPIC_##N>::publish                                       \
  }

const ExtraTopic EXTRA_TOPICS[] = {
  EXTRA_TOPIC(IMU_HIGH_FREQ),        EXTRA_TOPIC(GYRO_ACC_ORIGIN_HF),
  EXTRA_TOPIC(GYRO_ACC_CALIED),      EXTRA_TOPIC(GYRO_BIAS),
  EXTRA_TOPIC(GYRO_ACC_ABNORMAL),    EXTRA_TOPIC(BARO_PRESSURE_HF),
  EXTRA_TOPIC(BARO_TEMPERATURE_HF),  EXTRA_TOPIC(BARO_PRESS_TEMP_HF),
  EXTRA_TOPIC(BARO_ABNORMAL),        EXTRA_TOPIC(COMPASS_CALIED),
  EXTRA_TOPIC(COMPASS_ABNORMAL),     EXTRA_TOPIC(NAVI_POS),
  EXTRA_TOPIC(TORS_GYRO_RANGE),      EXTRA_TOPIC(GPS_DATA_HF),
  EXTRA_TOPIC(GPS_RAW_LF),           EXTRA_TOPIC(GPS_DATA_WITH_LEVEL),
  EXTRA_TOPIC(GPS_HEIGHT_WITH_FLAG), EXTRA_TOPIC(GPS_NUMSV_LF),
  EXTRA_TOPIC(GPS_SIGNAL_LEVEL_X),   EXTRA_TOPIC(GPS_CTRL_LEVEL_X),
  EXTRA_TOPIC(GPS_RAW_SIGNAL_LEVEL), EXTRA_TOPIC(GPS_ABNORMAL),
  EXTRA_TOPIC(RTK_RAW),
};
#undef EXTRA_TOPIC

const ExtraTopic* findExtraTopic(Telemetry::TopicName topic)
{
  for (const ExtraTopic& extra : EXTRA_TOPICS)
    if (extra.topic == topic)
      return &extra;
  return nullptr;
}

const ExtraTopic* findExtraTopic(std::string name)
{
  std::transform(name.begin(), name.end(), name.begin(), ::toupper);
  const std::string prefix = "TOPIC_";
  if (name.compare(0, prefix.size(), prefix) == 0)
    name.erase(0, prefix.size());
  for (const ExtraTopic& extra : EXTRA_TOPICS)
    if (name == extra.name)
      return &extra;
  return nullptr;
}

const unsigned OSDK_REFUSED_TOPIC_LIST = 0x10000;

std::string describeSubscribeAck(unsigned ack)
{
  if (ack == OSDK_REFUSED_TOPIC_LIST)
    return "OSDK refused the topic list";
  if (ack == ErrorCode::CommonACK::NO_RESPONSE_ERROR)
    return "no ACK from the FC";
  char code[8];
  snprintf(code, sizeof(code), "0x%02X", ack);
  std::string description = std::string("FC ack ") + code;
  if (ack == ErrorCode::SubscribeACK::ILLEGAL_UID)
    description += " (uid unknown on this FC)";
  else if (ack == ErrorCode::SubscribeACK::SOURCE_DEVICE_OFFLINE)
    description += " (source offline, e.g. GYRO_ACC_* without real sensors)";
  return description;
}

std::string rosTopicName(const char* name)
{
  std::string lower(name);
  std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
  return "dji_sdk/extra/" + lower;
}
} // namespace

void
DJISDKNode::advertiseExtraTelemetry(ros::NodeHandle& nh)
{
  extra_telemetry_publishers.resize(Telemetry::TOTAL_TOPIC_NUMBER);
  for (const ExtraTopic& extra : EXTRA_TOPICS)
    extra_telemetry_publishers[extra.topic] = extra.advertise(nh, rosTopicName(extra.name));
}

bool
DJISDKNode::setExtraTelemetry(const std::vector<std::string>& topic_names, int freq,
                              std::string& message, uint32_t& bytes_per_second)
{
  bytes_per_second = 0;
  if (telemetry_from_fc != USE_SUBSCRIBE || !vehicle->subscribe)
  {
    message = "extra telemetry needs data subscription (not available in broadcast mode)";
    return false;
  }

  std::vector<Telemetry::TopicName> topics;
  int payload_bytes = 0;
  for (const std::string& name : topic_names)
  {
    const ExtraTopic* extra = findExtraTopic(name);
    if (!extra)
    {
      std::ostringstream valid;
      for (const ExtraTopic& e : EXTRA_TOPICS)
        valid << " " << e.name;
      message = "unknown extra telemetry topic '" + name + "'; valid:" + valid.str();
      return false;
    }
    if (std::find(topics.begin(), topics.end(), extra->topic) != topics.end())
      continue;
    topics.push_back(extra->topic);
    payload_bytes += Telemetry::TopicDataBase[extra->topic].size;

    if (Telemetry::TopicDataBase[extra->topic].maxFreq < freq)
    {
      message = std::string(extra->name) + " allows at most " +
                std::to_string(Telemetry::TopicDataBase[extra->topic].maxFreq) + " Hz";
      return false;
    }
  }
  if (!topics.empty())
  {
    if (std::find(std::begin(VALID_FREQUENCIES), std::end(VALID_FREQUENCIES), freq) ==
        std::end(VALID_FREQUENCIES))
    {
      message = "frequency " + std::to_string(freq) + " Hz invalid; use 1, 5, 10, 50, 100, 200 or 400";
      return false;
    }
    if (payload_bytes > MAX_PACKAGE_PAYLOAD_BYTES)
    {
      message = "selection is " + std::to_string(payload_bytes) + " bytes, one package holds at most " +
                std::to_string(MAX_PACKAGE_PAYLOAD_BYTES);
      return false;
    }
    const int cost = freq * (payload_bytes + FRAME_OVERHEAD_BYTES);
    if (cost > extra_telemetry_max_bytes_per_sec)
    {
      message = "selection costs " + std::to_string(cost) + " B/s on the UART, over the " +
                std::to_string(extra_telemetry_max_bytes_per_sec) +
                " B/s budget (~extra_telemetry_max_bytes_per_sec)";
      return false;
    }
  }

  std::lock_guard<std::mutex> lock(extra_telemetry_mutex);

  const std::vector<Telemetry::TopicName> previous_topics = extra_telemetry_active_topics;
  const int                               previous_freq   = extra_telemetry_active_freq;
  if (extra_telemetry_package_maybe_on_fc)
  {
    const unsigned ack = removeExtraTelemetryPackage();
    if (ack != ErrorCode::SubscribeACK::SUCCESS)
    {
      message = "failed to remove the current extra telemetry package: " + describeSubscribeAck(ack);
      return false;
    }
  }

  if (topics.empty())
  {
    message = "extra telemetry stopped";
    return true;
  }

  const unsigned ack = startExtraTelemetryPackage(topics, freq);
  if (ack != ErrorCode::SubscribeACK::SUCCESS)
  {
    message = "selection not started: " + describeSubscribeAck(ack) + "; ";
    removeExtraTelemetryPackage();
    if (!previous_topics.empty() &&
        startExtraTelemetryPackage(previous_topics, previous_freq) == ErrorCode::SubscribeACK::SUCCESS)
      message += "previous selection restored";
    else
    {
      removeExtraTelemetryPackage();
      message += "no extra telemetry subscribed now";
    }
    return false;
  }

  bytes_per_second              = freq * (payload_bytes + FRAME_OVERHEAD_BYTES);

  std::ostringstream ok;
  ok << topics.size() << " topic(s) at " << freq << " Hz, " << bytes_per_second << " B/s:";
  for (Telemetry::TopicName topic : topics)
    ok << " " << findExtraTopic(topic)->name;
  message = ok.str();
  return true;
}

unsigned
DJISDKNode::startExtraTelemetryPackage(std::vector<Telemetry::TopicName> topics, int freq)
{
  if (!vehicle->subscribe->initPackageFromTopicList(PACKAGE_ID_EXTRA, topics.size(), topics.data(),
                                                    true, freq))
    return OSDK_REFUSED_TOPIC_LIST;
  // Also when the ACK is lost: the FC may have the package anyway.
  extra_telemetry_package_maybe_on_fc = true;
  // A successful remove clears the package's callback, so register on every start.
  vehicle->subscribe->registerUserPackageUnpackCallback(PACKAGE_ID_EXTRA, publishExtraData, this);

  ACK::ErrorCode ack = vehicle->subscribe->startPackage(PACKAGE_ID_EXTRA, WAIT_TIMEOUT);
  if (ACK::getError(ack))
    return ack.data;

  extra_telemetry_active_topics = topics;
  extra_telemetry_active_freq   = freq;
  return ErrorCode::SubscribeACK::SUCCESS;
}

unsigned
DJISDKNode::removeExtraTelemetryPackage()
{
  ACK::ErrorCode ack = vehicle->subscribe->removePackage(PACKAGE_ID_EXTRA, WAIT_TIMEOUT);
  if (ACK::getError(ack) && ack.data != ErrorCode::SubscribeACK::PACKAGE_DOES_NOT_EXIST)
    return ack.data;
  extra_telemetry_active_topics.clear();
  extra_telemetry_package_maybe_on_fc = false;
  return ErrorCode::SubscribeACK::SUCCESS;
}

bool
DJISDKNode::setExtraTelemetryCallback(dji_sdk::SetExtraTelemetry::Request&  request,
                                      dji_sdk::SetExtraTelemetry::Response& response)
{
  response.success = setExtraTelemetry(request.topics, request.frequency, response.message,
                                       response.bytes_per_second);
  if (response.success)
    ROS_INFO_STREAM("[dji_sdk] Extra telemetry: " << response.message);
  else
    ROS_WARN_STREAM("[dji_sdk] Extra telemetry request refused: " << response.message);
  return true;
}

void
DJISDKNode::publishExtraData(Vehicle* vehicle, RecvContainer recvFrame,
                             DJI::OSDK::UserData userData)
{
  const ros::Time now{ros::Time::now()};
  DJISDKNode*     p = reinterpret_cast<DJISDKNode*>(userData);

  std::unique_lock<std::mutex> lock(p->extra_telemetry_mutex, std::try_to_lock);
  if (!lock.owns_lock())
    return;

  const uint8_t* raw = recvFrame.recvData.raw_ack_array;
  if (raw[0] != PACKAGE_ID_EXTRA)
    return;
  const Telemetry::TimeStamp package_time_stamp =
    *reinterpret_cast<const Telemetry::TimeStamp*>(raw + 1);

  ros::Time msg_time;
  if (!p->getSub400HzTimestamp(package_time_stamp, now, msg_time))
    return;

  for (Telemetry::TopicName topic : p->extra_telemetry_active_topics)
    findExtraTopic(topic)->publish(vehicle, msg_time, p->extra_telemetry_publishers[topic]);
}
