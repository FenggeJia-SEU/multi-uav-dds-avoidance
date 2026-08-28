#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "DomainParticipantFactory.h"
#include "DomainParticipant.h"
#include "DefaultQos.h"
#include "Publisher.h"
#include "Subscriber.h"
#include "Topic.h"
#include "DataWriter.h"
#include "DataReader.h"
#include "DataWriterListener.h"
#include "DataReaderListener.h"
#include "ZRDDSCppWrapper.h"

#include "UavState.h"
#include "UavStateTypeSupport.h"
#include "UavStateDataWriter.h"
#include "UavStateDataReader.h"

namespace
{

volatile std::sig_atomic_t g_stop_requested = 0;

void onSignal(int)
{
    g_stop_requested = 1;
}

std::mutex g_console_mutex;

void logLine(const std::string& line)
{
    std::lock_guard<std::mutex> lock(g_console_mutex);
    std::cout << line << std::endl;
}

long long wallClockMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

struct ProbeConfig
{
    enum class Role
    {
        Publisher,
        Subscriber
    };

    enum class Reliability
    {
        BestEffort,
        Reliable
    };

    enum class TakeMode
    {
        Listener,
        Poll
    };

    Role role = Role::Subscriber;
    Reliability reliability = Reliability::BestEffort;
    TakeMode take_mode = TakeMode::Listener;

    DDS::DomainId_t domain_id = 80;
    std::string topic_name = "UAV_STATE_QOS_PROBE";
    unsigned long uav_id = 9001;

    int history_depth = 1;
    int deadline_ms = 0;
    int lifespan_ms = 0;
    int liveliness_lease_ms = 0;

    int interval_ms = 100;
    int count = 0;
    int linger_ms = 0;

    int poll_ms = 100;
    int initial_wait_ms = 0;
    int duration_ms = 0;
};

struct ProbeMetrics
{
    std::atomic<unsigned long long> samples_received{0};
    std::atomic<unsigned long long> invalid_samples{0};

    std::atomic<unsigned long long> reader_deadline_missed{0};
    std::atomic<unsigned long long> reader_liveliness_changed{0};
    std::atomic<unsigned long long> reader_sample_lost{0};
    std::atomic<unsigned long long> reader_sample_rejected{0};
    std::atomic<unsigned long long> reader_incompatible_qos{0};
    std::atomic<long long> reader_matches{0};

    std::atomic<unsigned long long> writer_deadline_missed{0};
    std::atomic<unsigned long long> writer_liveliness_lost{0};
    std::atomic<unsigned long long> writer_incompatible_qos{0};
    std::atomic<long long> writer_matches{0};

    std::atomic<long long> last_receive_wallclock_ms{0};
};

DDS::Duration_t durationFromMs(int milliseconds)
{
    DDS::Duration_t duration;
    duration.sec = milliseconds / 1000;
    duration.nanosec = (milliseconds % 1000) * 1000000;
    return duration;
}

const char* reliabilityName(ProbeConfig::Reliability reliability)
{
    return reliability == ProbeConfig::Reliability::Reliable
        ? "RELIABLE"
        : "BEST_EFFORT";
}

const char* takeModeName(ProbeConfig::TakeMode mode)
{
    return mode == ProbeConfig::TakeMode::Listener
        ? "listener"
        : "poll";
}

void printUsage(const char* executable)
{
    std::cout
        << "ZRDDS QoS probe for the generated UavState type\n\n"
        << "Usage:\n"
        << "  " << executable << " pub [options]\n"
        << "  " << executable << " sub [options]\n\n"
        << "Common options:\n"
        << "  --domain <id>                 DDS domain (default 80)\n"
        << "  --topic <name>                Topic name (default UAV_STATE_QOS_PROBE)\n"
        << "  --reliability <best_effort|reliable>\n"
        << "  --history-depth <n>           KEEP_LAST depth (default 1)\n"
        << "  --deadline-ms <ms>            0 keeps the SDK default/infinite deadline\n"
        << "  --liveliness-lease-ms <ms>    AUTOMATIC liveliness lease; 0 keeps default\n"
        << "  --duration-ms <ms>            Stop normally after this time; 0 = no limit\n\n"
        << "Publisher options:\n"
        << "  --uav-id <id>                 Key value used by publisher (default 9001)\n"
        << "  --interval-ms <ms>            Delay between writes (default 100)\n"
        << "  --count <n>                   Number of writes; 0 = unlimited\n"
        << "  --lifespan-ms <ms>            Writer Lifespan; 0 keeps SDK default\n"
        << "  --linger-ms <ms>              Stay alive after final write\n\n"
        << "Subscriber options:\n"
        << "  --take-mode <listener|poll>   listener for events, poll for History/Lifespan\n"
        << "  --poll-ms <ms>                Poll period in poll mode (default 100)\n"
        << "  --initial-wait-ms <ms>        Wait before the first take in poll mode\n\n"
        << "Probe convention:\n"
        << "  position.east_m carries an increasing sequence number so History tests\n"
        << "  can identify which samples survive. The program does not change IDL.\n";
}

bool parseInt(const char* text, int& value)
{
    if (text == nullptr || *text == '\0')
    {
        return false;
    }

    char* end = nullptr;
    const long parsed = std::strtol(text, &end, 10);

    if (end == text || *end != '\0')
    {
        return false;
    }

    value = static_cast<int>(parsed);
    return true;
}

bool parseUnsignedLong(const char* text, unsigned long& value)
{
    if (text == nullptr || *text == '\0')
    {
        return false;
    }

    char* end = nullptr;
    const unsigned long parsed = std::strtoul(text, &end, 10);

    if (end == text || *end != '\0')
    {
        return false;
    }

    value = parsed;
    return true;
}

bool parseArguments(int argc, char** argv, ProbeConfig& config)
{
    if (argc < 2)
    {
        return false;
    }

    if (std::strcmp(argv[1], "pub") == 0)
    {
        config.role = ProbeConfig::Role::Publisher;
    }
    else if (std::strcmp(argv[1], "sub") == 0)
    {
        config.role = ProbeConfig::Role::Subscriber;
    }
    else
    {
        return false;
    }

    for (int i = 2; i < argc; ++i)
    {
        const std::string option = argv[i];

        auto requireValue = [&](const char*& value) -> bool
        {
            if (i + 1 >= argc)
            {
                std::cerr << "Missing value for " << option << std::endl;
                return false;
            }

            value = argv[++i];
            return true;
        };

        const char* value = nullptr;

        if (option == "--domain")
        {
            int parsed = 0;
            if (!requireValue(value) || !parseInt(value, parsed) || parsed < 0)
            {
                return false;
            }
            config.domain_id = static_cast<DDS::DomainId_t>(parsed);
        }
        else if (option == "--topic")
        {
            if (!requireValue(value))
            {
                return false;
            }
            config.topic_name = value;
        }
        else if (option == "--uav-id")
        {
            if (!requireValue(value) || !parseUnsignedLong(value, config.uav_id) || config.uav_id == 0)
            {
                return false;
            }
        }
        else if (option == "--history-depth")
        {
            if (!requireValue(value) || !parseInt(value, config.history_depth) || config.history_depth <= 0)
            {
                return false;
            }
        }
        else if (option == "--deadline-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.deadline_ms) || config.deadline_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--lifespan-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.lifespan_ms) || config.lifespan_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--liveliness-lease-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.liveliness_lease_ms) || config.liveliness_lease_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--interval-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.interval_ms) || config.interval_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--count")
        {
            if (!requireValue(value) || !parseInt(value, config.count) || config.count < 0)
            {
                return false;
            }
        }
        else if (option == "--linger-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.linger_ms) || config.linger_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--poll-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.poll_ms) || config.poll_ms <= 0)
            {
                return false;
            }
        }
        else if (option == "--initial-wait-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.initial_wait_ms) || config.initial_wait_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--duration-ms")
        {
            if (!requireValue(value) || !parseInt(value, config.duration_ms) || config.duration_ms < 0)
            {
                return false;
            }
        }
        else if (option == "--reliability")
        {
            if (!requireValue(value))
            {
                return false;
            }

            if (std::strcmp(value, "best_effort") == 0)
            {
                config.reliability = ProbeConfig::Reliability::BestEffort;
            }
            else if (std::strcmp(value, "reliable") == 0)
            {
                config.reliability = ProbeConfig::Reliability::Reliable;
            }
            else
            {
                return false;
            }
        }
        else if (option == "--take-mode")
        {
            if (!requireValue(value))
            {
                return false;
            }

            if (std::strcmp(value, "listener") == 0)
            {
                config.take_mode = ProbeConfig::TakeMode::Listener;
            }
            else if (std::strcmp(value, "poll") == 0)
            {
                config.take_mode = ProbeConfig::TakeMode::Poll;
            }
            else
            {
                return false;
            }
        }
        else if (option == "--help" || option == "-h")
        {
            printUsage(argv[0]);
            std::exit(EXIT_SUCCESS);
        }
        else
        {
            std::cerr << "Unknown option: " << option << std::endl;
            return false;
        }
    }

    if (config.role == ProbeConfig::Role::Subscriber && config.lifespan_ms != 0)
    {
        std::cerr << "Note: --lifespan-ms is a DataWriter QoS and is ignored by subscriber." << std::endl;
    }

    return true;
}

void printConfig(const ProbeConfig& config)
{
    std::ostringstream out;
    out
        << "[CONFIG] role="
        << (config.role == ProbeConfig::Role::Publisher ? "publisher" : "subscriber")
        << " domain=" << config.domain_id
        << " topic=" << config.topic_name
        << " reliability=" << reliabilityName(config.reliability)
        << " history=KEEP_LAST(" << config.history_depth << ")"
        << " deadline_ms=" << config.deadline_ms
        << " liveliness=AUTOMATIC"
        << " lease_ms=" << config.liveliness_lease_ms;

    if (config.role == ProbeConfig::Role::Publisher)
    {
        out
            << " uav_id=" << config.uav_id
            << " interval_ms=" << config.interval_ms
            << " count=" << config.count
            << " lifespan_ms=" << config.lifespan_ms
            << " linger_ms=" << config.linger_ms;
    }
    else
    {
        out
            << " take_mode=" << takeModeName(config.take_mode)
            << " poll_ms=" << config.poll_ms
            << " initial_wait_ms=" << config.initial_wait_ms;
    }

    out << " duration_ms=" << config.duration_ms;
    logLine(out.str());
}

class ReaderListener final : public DDS::DataReaderListener
{
public:
    ReaderListener(ProbeMetrics& metrics, bool take_data)
        : metrics_(metrics), take_data_(take_data)
    {
    }

    void on_requested_deadline_missed(
        DDS::DataReader*,
        const DDS::RequestedDeadlineMissedStatus& status) override
    {
        metrics_.reader_deadline_missed.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] requested_deadline_missed total=" << status.total_count
            << " change=" << status.total_count_change;
        logLine(out.str());
    }

    void on_requested_incompatible_qos(
        DDS::DataReader*,
        const DDS::RequestedIncompatibleQosStatus& status) override
    {
        metrics_.reader_incompatible_qos.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] requested_incompatible_qos total=" << status.total_count
            << " change=" << status.total_count_change
            << " last_policy_id=" << status.last_policy_id;
        logLine(out.str());
    }

    void on_sample_rejected(
        DDS::DataReader*,
        const DDS::SampleRejectedStatus& status) override
    {
        metrics_.reader_sample_rejected.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] sample_rejected total=" << status.total_count
            << " change=" << status.total_count_change;
        logLine(out.str());
    }

    void on_liveliness_changed(
        DDS::DataReader*,
        const DDS::LivelinessChangedStatus& status) override
    {
        metrics_.reader_liveliness_changed.fetch_add(1);
        std::ostringstream out;
        out << "[EVENT] liveliness_changed alive=" << status.alive_count
            << " alive_change=" << status.alive_count_change
            << " not_alive=" << status.not_alive_count
            << " not_alive_change=" << status.not_alive_count_change;
        logLine(out.str());
    }

    void on_data_available(DDS::DataReader* reader) override
    {
        if (!take_data_)
        {
            return;
        }

        takeAvailable(reader, metrics_);
    }

    void on_subscription_matched(
        DDS::DataReader*,
        const DDS::SubscriptionMatchedStatus& status) override
    {
        metrics_.reader_matches.store(status.current_count);
        std::ostringstream out;
        out << "[EVENT] subscription_matched current=" << status.current_count
            << " current_change=" << status.current_count_change
            << " total=" << status.total_count;
        logLine(out.str());
    }

    void on_sample_lost(
        DDS::DataReader*,
        const DDS::SampleLostStatus& status) override
    {
        metrics_.reader_sample_lost.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] sample_lost total=" << status.total_count
            << " change=" << status.total_count_change;
        logLine(out.str());
    }

    static unsigned long long takeAvailable(
        DDS::DataReader* reader,
        ProbeMetrics& metrics)
    {
        ::UavStateDataReader* state_reader =
            dynamic_cast<::UavStateDataReader*>(reader);

        if (state_reader == nullptr)
        {
            logLine("[ERROR] DataReader cannot be cast to UavStateDataReader");
            return 0;
        }

        ::UavStateSeq data_values;
        DDS::SampleInfoSeq sample_infos;

        const DDS::ReturnCode_t result = state_reader->take(
            data_values,
            sample_infos,
            LENGTH_UNLIMITED,
            DDS::ANY_SAMPLE_STATE,
            DDS::ANY_VIEW_STATE,
            DDS::ANY_INSTANCE_STATE);

        if (result == DDS::RETCODE_NO_DATA)
        {
            return 0;
        }

        if (result != DDS::RETCODE_OK)
        {
            std::ostringstream out;
            out << "[ERROR] take() failed, return_code=" << result;
            logLine(out.str());
            return 0;
        }

        unsigned long long valid_count = 0;

        for (unsigned int i = 0; i < sample_infos.length(); ++i)
        {
            if (!sample_infos[i].valid_data)
            {
                metrics.invalid_samples.fetch_add(1);
                continue;
            }

            const ::UavState& sample = data_values[i];
            const unsigned long long total = metrics.samples_received.fetch_add(1) + 1;
            metrics.last_receive_wallclock_ms.store(wallClockMs());
            ++valid_count;

            std::ostringstream out;
            out << std::fixed << std::setprecision(0)
                << "[DATA] total=" << total
                << " uav_id=" << sample.uav_id
                << " seq=" << sample.position.east_m
                << " timestamp_ms=" << sample.timestamp_ms;
            logLine(out.str());
        }

        state_reader->return_loan(data_values, sample_infos);
        return valid_count;
    }

private:
    ProbeMetrics& metrics_;
    bool take_data_;
};

class WriterListener final : public DDS::DataWriterListener
{
public:
    explicit WriterListener(ProbeMetrics& metrics)
        : metrics_(metrics)
    {
    }

    void on_offered_deadline_missed(
        DDS::DataWriter*,
        const DDS::OfferedDeadlineMissedStatus& status) override
    {
        metrics_.writer_deadline_missed.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] offered_deadline_missed total=" << status.total_count
            << " change=" << status.total_count_change;
        logLine(out.str());
    }

    void on_offered_incompatible_qos(
        DDS::DataWriter*,
        const DDS::OfferedIncompatibleQosStatus& status) override
    {
        metrics_.writer_incompatible_qos.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] offered_incompatible_qos total=" << status.total_count
            << " change=" << status.total_count_change
            << " last_policy_id=" << status.last_policy_id;
        logLine(out.str());
    }

    void on_liveliness_lost(
        DDS::DataWriter*,
        const DDS::LivelinessLostStatus& status) override
    {
        metrics_.writer_liveliness_lost.store(status.total_count);
        std::ostringstream out;
        out << "[EVENT] liveliness_lost total=" << status.total_count
            << " change=" << status.total_count_change;
        logLine(out.str());
    }

    void on_publication_matched(
        DDS::DataWriter*,
        const DDS::PublicationMatchedStatus& status) override
    {
        metrics_.writer_matches.store(status.current_count);
        std::ostringstream out;
        out << "[EVENT] publication_matched current=" << status.current_count
            << " current_change=" << status.current_count_change
            << " total=" << status.total_count;
        logLine(out.str());
    }

private:
    ProbeMetrics& metrics_;
};

class ProbeEntities
{
public:
    explicit ProbeEntities(const ProbeConfig& config)
        : config_(config), reader_listener_(metrics_, config.take_mode == ProbeConfig::TakeMode::Listener), writer_listener_(metrics_)
    {
    }

    ~ProbeEntities()
    {
        cleanup();
    }

    bool create()
    {
        factory_ = DDS::DomainParticipantFactory::get_instance();
        if (factory_ == nullptr)
        {
            return fail("DomainParticipantFactory::get_instance() returned null");
        }

        participant_ = factory_->create_participant(
            config_.domain_id,
            DDS::DOMAINPARTICIPANT_QOS_DEFAULT,
            nullptr,
            DDS::STATUS_MASK_NONE);

        if (participant_ == nullptr)
        {
            return fail("create_participant() failed");
        }

        const DDS::Char* type_name = ::UavStateTypeSupport::get_instance()->get_type_name();
        if (type_name == nullptr)
        {
            return fail("UavStateTypeSupport::get_type_name() returned null");
        }

        if (::UavStateTypeSupport::get_instance()->register_type(participant_, type_name) != DDS::RETCODE_OK)
        {
            return fail("UavStateTypeSupport::register_type() failed");
        }

        topic_ = participant_->create_topic(
            config_.topic_name.c_str(),
            type_name,
            DDS::TOPIC_QOS_DEFAULT,
            nullptr,
            DDS::STATUS_MASK_NONE);

        if (topic_ == nullptr)
        {
            return fail("create_topic() failed");
        }

        if (config_.role == ProbeConfig::Role::Publisher)
        {
            return createPublisher();
        }

        return createSubscriber();
    }

    int run()
    {
        return config_.role == ProbeConfig::Role::Publisher
            ? runPublisher()
            : runSubscriber();
    }

private:
    bool createPublisher()
    {
        publisher_ = participant_->create_publisher(
            DDS::PUBLISHER_QOS_DEFAULT,
            nullptr,
            DDS::STATUS_MASK_NONE);

        if (publisher_ == nullptr)
        {
            return fail("create_publisher() failed");
        }

        DDS::DataWriterQos qos;
        if (publisher_->get_default_datawriter_qos(qos) != DDS::RETCODE_OK)
        {
            return fail("get_default_datawriter_qos() failed");
        }

        qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
        qos.history.depth = config_.history_depth;
        qos.reliability.kind = config_.reliability == ProbeConfig::Reliability::Reliable
            ? DDS::RELIABLE_RELIABILITY_QOS
            : DDS::BEST_EFFORT_RELIABILITY_QOS;

        if (config_.deadline_ms > 0)
        {
            qos.deadline.period = durationFromMs(config_.deadline_ms);
        }

        if (config_.lifespan_ms > 0)
        {
            qos.lifespan.duration = durationFromMs(config_.lifespan_ms);
        }

        if (config_.liveliness_lease_ms > 0)
        {
            qos.liveliness.kind = DDS::AUTOMATIC_LIVELINESS_QOS;
            qos.liveliness.lease_duration = durationFromMs(config_.liveliness_lease_ms);
        }

        const auto mask =
            DDS::OFFERED_DEADLINE_MISSED_STATUS |
            DDS::OFFERED_INCOMPATIBLE_QOS_STATUS |
            DDS::LIVELINESS_LOST_STATUS |
            DDS::PUBLICATION_MATCHED_STATUS;

        data_writer_ = publisher_->create_datawriter(
            topic_,
            qos,
            &writer_listener_,
            mask);

        if (data_writer_ == nullptr)
        {
            return fail("create_datawriter() failed");
        }

        state_writer_ = dynamic_cast<::UavStateDataWriter*>(data_writer_);
        if (state_writer_ == nullptr)
        {
            return fail("DataWriter cannot be cast to UavStateDataWriter");
        }

        return true;
    }

    bool createSubscriber()
    {
        subscriber_ = participant_->create_subscriber(
            DDS::SUBSCRIBER_QOS_DEFAULT,
            nullptr,
            DDS::STATUS_MASK_NONE);

        if (subscriber_ == nullptr)
        {
            return fail("create_subscriber() failed");
        }

        DDS::DataReaderQos qos;
        if (subscriber_->get_default_datareader_qos(qos) != DDS::RETCODE_OK)
        {
            return fail("get_default_datareader_qos() failed");
        }

        qos.history.kind = DDS::KEEP_LAST_HISTORY_QOS;
        qos.history.depth = config_.history_depth;
        qos.reliability.kind = config_.reliability == ProbeConfig::Reliability::Reliable
            ? DDS::RELIABLE_RELIABILITY_QOS
            : DDS::BEST_EFFORT_RELIABILITY_QOS;

        if (config_.deadline_ms > 0)
        {
            qos.deadline.period = durationFromMs(config_.deadline_ms);
        }

        if (config_.liveliness_lease_ms > 0)
        {
            qos.liveliness.kind = DDS::AUTOMATIC_LIVELINESS_QOS;
            qos.liveliness.lease_duration = durationFromMs(config_.liveliness_lease_ms);
        }

        auto mask =
            DDS::REQUESTED_DEADLINE_MISSED_STATUS |
            DDS::REQUESTED_INCOMPATIBLE_QOS_STATUS |
            DDS::SAMPLE_REJECTED_STATUS |
            DDS::LIVELINESS_CHANGED_STATUS |
            DDS::SUBSCRIPTION_MATCHED_STATUS |
            DDS::SAMPLE_LOST_STATUS;

        if (config_.take_mode == ProbeConfig::TakeMode::Listener)
        {
            mask |= DDS::DATA_AVAILABLE_STATUS;
        }

        data_reader_ = subscriber_->create_datareader(
            topic_,
            qos,
            &reader_listener_,
            mask);

        if (data_reader_ == nullptr)
        {
            return fail("create_datareader() failed");
        }

        state_reader_ = dynamic_cast<::UavStateDataReader*>(data_reader_);
        if (state_reader_ == nullptr)
        {
            return fail("DataReader cannot be cast to UavStateDataReader");
        }

        return true;
    }

    int runPublisher()
    {
        const auto started_at = std::chrono::steady_clock::now();
        int sequence = 0;

        while (!g_stop_requested)
        {
            if (config_.count > 0 && sequence >= config_.count)
            {
                break;
            }

            if (durationExpired(started_at))
            {
                break;
            }

            ++sequence;

            ::UavState sample;
            sample.uav_id = config_.uav_id;
            sample.timestamp_ms = static_cast<DDS_ULongLong>(wallClockMs());

            // Probe-only convention: encode the sequence number in east_m.
            sample.position.east_m = static_cast<DDS_Double>(sequence);
            sample.position.north_m = 0.0;
            sample.position.up_m = 0.0;

            sample.velocity.east_mps = 0.0;
            sample.velocity.north_mps = 0.0;
            sample.velocity.up_mps = 0.0;

            const DDS::ReturnCode_t result = state_writer_->write(
                sample,
                DDS::HANDLE_NIL_NATIVE);

            std::ostringstream out;
            out << "[WRITE] seq=" << sequence
                << " timestamp_ms=" << sample.timestamp_ms
                << " result=" << result;
            logLine(out.str());

            if (result != DDS::RETCODE_OK)
            {
                printSummary();
                return EXIT_FAILURE;
            }

            if (config_.interval_ms > 0)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(config_.interval_ms));
            }
        }

        if (config_.linger_ms > 0 && !g_stop_requested)
        {
            std::ostringstream out;
            out << "[INFO] final write complete; keeping writer alive for "
                << config_.linger_ms << " ms";
            logLine(out.str());
            sleepInterruptibly(config_.linger_ms, started_at);
        }

        printSummary();
        return EXIT_SUCCESS;
    }

    int runSubscriber()
    {
        const auto started_at = std::chrono::steady_clock::now();

        if (config_.take_mode == ProbeConfig::TakeMode::Poll && config_.initial_wait_ms > 0)
        {
            std::ostringstream out;
            out << "[INFO] poll mode: delaying first take for "
                << config_.initial_wait_ms << " ms";
            logLine(out.str());
            sleepInterruptibly(config_.initial_wait_ms, started_at);
        }

        while (!g_stop_requested && !durationExpired(started_at))
        {
            if (config_.take_mode == ProbeConfig::TakeMode::Poll)
            {
                ReaderListener::takeAvailable(data_reader_, metrics_);
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(
                config_.take_mode == ProbeConfig::TakeMode::Poll
                    ? config_.poll_ms
                    : 100));
        }

        if (config_.take_mode == ProbeConfig::TakeMode::Poll)
        {
            ReaderListener::takeAvailable(data_reader_, metrics_);
        }

        printSummary();
        return EXIT_SUCCESS;
    }

    bool durationExpired(const std::chrono::steady_clock::time_point& started_at) const
    {
        if (config_.duration_ms <= 0)
        {
            return false;
        }

        const long long elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - started_at).count();

        return elapsed >= config_.duration_ms;
    }

    void sleepInterruptibly(
        int milliseconds,
        const std::chrono::steady_clock::time_point& started_at)
    {
        int remaining = milliseconds;

        while (!g_stop_requested && remaining > 0 && !durationExpired(started_at))
        {
            const int chunk = remaining > 100 ? 100 : remaining;
            std::this_thread::sleep_for(std::chrono::milliseconds(chunk));
            remaining -= chunk;
        }
    }

    void printSummary() const
    {
        std::ostringstream out;
        out
            << "[SUMMARY] samples_received=" << metrics_.samples_received.load()
            << " invalid_samples=" << metrics_.invalid_samples.load()
            << " reader_deadline_missed=" << metrics_.reader_deadline_missed.load()
            << " reader_liveliness_changed=" << metrics_.reader_liveliness_changed.load()
            << " reader_sample_lost=" << metrics_.reader_sample_lost.load()
            << " reader_sample_rejected=" << metrics_.reader_sample_rejected.load()
            << " reader_incompatible_qos=" << metrics_.reader_incompatible_qos.load()
            << " reader_matches=" << metrics_.reader_matches.load()
            << " writer_deadline_missed=" << metrics_.writer_deadline_missed.load()
            << " writer_liveliness_lost=" << metrics_.writer_liveliness_lost.load()
            << " writer_incompatible_qos=" << metrics_.writer_incompatible_qos.load()
            << " writer_matches=" << metrics_.writer_matches.load()
            << " last_receive_wallclock_ms=" << metrics_.last_receive_wallclock_ms.load();
        logLine(out.str());
    }

    bool fail(const char* message)
    {
        std::ostringstream out;
        out << "[ERROR] " << message;
        logLine(out.str());
        return false;
    }

    void cleanup()
    {
        state_writer_ = nullptr;
        state_reader_ = nullptr;
        data_writer_ = nullptr;
        data_reader_ = nullptr;
        topic_ = nullptr;
        publisher_ = nullptr;
        subscriber_ = nullptr;

        if (participant_ != nullptr)
        {
            participant_->delete_contained_entities();

            if (factory_ != nullptr)
            {
                factory_->delete_participant(participant_);
            }
        }

        participant_ = nullptr;
        factory_ = nullptr;
    }

private:
    const ProbeConfig& config_;
    ProbeMetrics metrics_;
    ReaderListener reader_listener_;
    WriterListener writer_listener_;

    DDS::DomainParticipantFactory* factory_ = nullptr;
    DDS::DomainParticipant* participant_ = nullptr;
    DDS::Topic* topic_ = nullptr;
    DDS::Publisher* publisher_ = nullptr;
    DDS::Subscriber* subscriber_ = nullptr;
    DDS::DataWriter* data_writer_ = nullptr;
    DDS::DataReader* data_reader_ = nullptr;
    ::UavStateDataWriter* state_writer_ = nullptr;
    ::UavStateDataReader* state_reader_ = nullptr;
};

} // namespace

int main(int argc, char** argv)
{
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    ProbeConfig config;
    if (!parseArguments(argc, argv, config))
    {
        printUsage(argv[0]);
        return EXIT_FAILURE;
    }

    printConfig(config);

    ProbeEntities probe(config);
    if (!probe.create())
    {
        return EXIT_FAILURE;
    }

    return probe.run();
}
