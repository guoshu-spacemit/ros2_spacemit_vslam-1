/**
 * @file ros2_native_dds.h
 * @brief Subscribe to ROS odometry and point clouds using Fast DDS.
 */
#ifndef ROS2_NATIVE_DDS_H
#define ROS2_NATIVE_DDS_H

#include <atomic>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <fastcdr/config.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/detail/odometry__rosidl_typesupport_fastrtps_cpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/detail/point_cloud2__rosidl_typesupport_fastrtps_cpp.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/DataReaderListener.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TopicDataType.hpp>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <fastdds/rtps/transport/shared_mem/SharedMemTransportDescriptor.h>

namespace plan_env
{
template <class Message>
struct NativeDdsTraits;

template <>
struct NativeDdsTraits<sensor_msgs::msg::PointCloud2>
{
    static const char* GetTypeName()
    {
        return "sensor_msgs::msg::dds_::PointCloud2_";
    }

    static size_t GetMaxSize()
    {
        return 8 * 1024 * 1024;
    }

    static bool Serialize(const sensor_msgs::msg::PointCloud2& m, eprosima::fastcdr::Cdr& c)
    {
        return sensor_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(m, c);
    }

    static bool Deserialize(eprosima::fastcdr::Cdr& c, sensor_msgs::msg::PointCloud2& m)
    {
        return sensor_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(c, m);
    }

    static size_t GetSize(const sensor_msgs::msg::PointCloud2& m, size_t a)
    {
        return sensor_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(m, a);
    }
};

template <>
struct NativeDdsTraits<nav_msgs::msg::Odometry>
{
    static const char* GetTypeName()
    {
        return "nav_msgs::msg::dds_::Odometry_";
    }

    static size_t GetMaxSize()
    {
        return 4096;
    }

    static bool Serialize(const nav_msgs::msg::Odometry& m, eprosima::fastcdr::Cdr& c)
    {
        return nav_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(m, c);
    }

    static bool Deserialize(eprosima::fastcdr::Cdr& c, nav_msgs::msg::Odometry& m)
    {
        return nav_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(c, m);
    }

    static size_t GetSize(const nav_msgs::msg::Odometry& m, size_t a)
    {
        return nav_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(m, a);
    }
};

template <class Message>
class NativeDdsType final : public eprosima::fastdds::dds::TopicDataType
{
    // Fast CDR 2 moved the enumeration and changed its default to XCDRv2.
    // Keep the DDS CDR wire encoding used by the Humble producer.
#if FASTCDR_VERSION_MAJOR >= 2
    static constexpr auto kDdsEncoding = eprosima::fastcdr::DDS_CDR;
#else
    static constexpr auto kDdsEncoding = eprosima::fastcdr::Cdr::DDS_CDR;
#endif

public:
    NativeDdsType()
    {
        setName(NativeDdsTraits<Message>::GetTypeName());
        m_typeSize = static_cast<uint32_t>(NativeDdsTraits<Message>::GetMaxSize());
        m_isGetKeyDefined = false;
    }

    bool serialize(void* data, eprosima::fastrtps::rtps::SerializedPayload_t* payload) override
    {
        eprosima::fastcdr::FastBuffer buffer(
            reinterpret_cast<char*>(payload->data), payload->max_size);
        eprosima::fastcdr::Cdr cdr(buffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, kDdsEncoding);
        cdr.serialize_encapsulation();
        if (!NativeDdsTraits<Message>::Serialize(*static_cast<Message*>(data), cdr))
            return false;
#if FASTCDR_VERSION_MAJOR >= 2
        payload->length = static_cast<uint32_t>(cdr.get_serialized_data_length());
#else
        payload->length = static_cast<uint32_t>(cdr.getSerializedDataLength());
#endif
        payload->encapsulation = CDR_LE;
        return true;
    }

    bool deserialize(eprosima::fastrtps::rtps::SerializedPayload_t* payload, void* data) override
    {
        eprosima::fastcdr::FastBuffer buffer(
            reinterpret_cast<char*>(payload->data), payload->length);
        eprosima::fastcdr::Cdr cdr(buffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, kDdsEncoding);
        cdr.read_encapsulation();
        return NativeDdsTraits<Message>::Deserialize(cdr, *static_cast<Message*>(data));
    }

    std::function<uint32_t()> getSerializedSizeProvider(void* data) override
    {
        return [data]()
        {
            return static_cast<uint32_t>(
                NativeDdsTraits<Message>::GetSize(*static_cast<Message*>(data), 0) + 4);
        };
    }

    void* createData() override
    {
        return new Message();
    }

    void deleteData(void* data) override
    {
        delete static_cast<Message*>(data);
    }

    bool getKey(void*, eprosima::fastrtps::rtps::InstanceHandle_t*, bool) override
    {
        return false;
    }
};

inline std::string GetNativeDdsTopic(std::string topic)
{
    if (topic.rfind("rt/", 0) == 0)
        return topic;
    if (!topic.empty() && topic.front() == '/')
        return "rt" + topic;
    return "rt/" + topic;
}

class NativeDdsContext
{
public:
    explicit NativeDdsContext(uint32_t domain, bool shared_memory_only = false)
    {
        eprosima::fastdds::dds::DomainParticipantQos qos;
        qos.name("scan_planner_input");
        qos.transport().use_builtin_transports = false;
        qos.transport().user_transports.push_back(
            std::make_shared<eprosima::fastdds::rtps::SharedMemTransportDescriptor>());
        if (!shared_memory_only)
            qos.transport().user_transports.push_back(
                std::make_shared<eprosima::fastdds::rtps::UDPv4TransportDescriptor>());
        participant =
            eprosima::fastdds::dds::DomainParticipantFactory::get_instance()->create_participant(
                domain, qos);
        if (!participant)
            throw std::runtime_error("DDS participant creation failed");
        subscriber =
            participant->create_subscriber(eprosima::fastdds::dds::SUBSCRIBER_QOS_DEFAULT, nullptr);
        if (!subscriber)
            throw std::runtime_error("DDS subscriber creation failed");
    }

    ~NativeDdsContext()
    {
        if (participant)
        {
            participant->delete_contained_entities();
            eprosima::fastdds::dds::DomainParticipantFactory::get_instance()->delete_participant(
                participant);
        }
    }

    eprosima::fastdds::dds::DomainParticipant* participant{nullptr};
    eprosima::fastdds::dds::Subscriber* subscriber{nullptr};
};

template <class Message>
class NativeDdsSubscriber
{
public:
    using Callback = std::function<void(std::shared_ptr<const Message>)>;

    NativeDdsSubscriber(const std::string& topic, Callback callback, uint32_t domain = 0,
        std::shared_ptr<NativeDdsContext> context = nullptr)
        : callback_(std::move(callback)), listener_(callback_), type_(new NativeDdsType<Message>()),
            context_(std::move(context))
    {
        if (!context_)
            context_ = std::make_shared<NativeDdsContext>(domain);
        participant_ = context_->participant;
        type_.register_type(participant_);
        subscriber_ = context_->subscriber;
        topic_ = participant_->create_topic(GetNativeDdsTopic(topic), type_.get_type_name(),
            eprosima::fastdds::dds::TOPIC_QOS_DEFAULT);
        eprosima::fastdds::dds::DataReaderQos rq;
        rq.reliability().kind = eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
        rq.history().kind = eprosima::fastdds::dds::KEEP_LAST_HISTORY_QOS;
        rq.history().depth = 1;
        reader_ = subscriber_->create_datareader(topic_, rq, &listener_);
    }

    ~NativeDdsSubscriber()
    {
        if (!participant_)
            return;
        if (reader_)
            subscriber_->delete_datareader(reader_);
        if (topic_)
            participant_->delete_topic(topic_);
    }

private:
    struct Listener final : eprosima::fastdds::dds::DataReaderListener
    {
        explicit Listener(Callback cb) : callback(std::move(cb)) {}

        void on_data_available(eprosima::fastdds::dds::DataReader* reader) override
        {
            Message message;
            eprosima::fastdds::dds::SampleInfo info;
            while (reader->take_next_sample(&message, &info) ==
                eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK)
                if (info.valid_data)
                {
                    callback(std::make_shared<const Message>(std::move(message)));
                    message = Message();
                }
        }

        Callback callback;
    };

    Callback callback_;
    Listener listener_;
    eprosima::fastdds::dds::TypeSupport type_;
    std::shared_ptr<NativeDdsContext> context_;
    eprosima::fastdds::dds::DomainParticipant* participant_{nullptr};
    eprosima::fastdds::dds::Subscriber* subscriber_{nullptr};
    eprosima::fastdds::dds::Topic* topic_{nullptr};
    eprosima::fastdds::dds::DataReader* reader_{nullptr};
};
} // namespace plan_env

#endif // ROS2_NATIVE_DDS_H
