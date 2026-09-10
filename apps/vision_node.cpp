#include <chrono>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/vision/VisionNode.hpp"

namespace
{

struct Options
{
    std::uint32_t domain_id = 80;
    multi_uav::core::UavId source_id = 7301;
    std::uint32_t frame_count = 20;
    std::uint32_t interval_ms = 100;
    bool synthetic = false;
    bool describe = false;
};

std::uint64_t parseUnsigned(const std::string& text, const char* option)
{
    std::size_t parsed = 0;
    unsigned long long value = 0;
    try { value = std::stoull(text, &parsed, 10); }
    catch (const std::exception&)
    {
        throw std::runtime_error(std::string("invalid ") + option);
    }
    if (parsed != text.size())
        throw std::runtime_error(std::string("invalid ") + option);
    return static_cast<std::uint64_t>(value);
}

void printUsage()
{
    std::cout
        << "VisionNode publishes normalized image detections on DDS "
           "OBJECT_DETECTION.\n\n"
        << "This PR ships a deterministic --synthetic backend for transport "
           "verification.\n"
        << "Production YOLO/segmentation adapters implement IObjectDetector "
           "without changing DDS.\n\n"
        << "Options:\n"
        << "  --synthetic               run deterministic detector backend\n"
        << "  --domain-id <0..230>      DDS domain (default: 80)\n"
        << "  --source-id <uint32>      camera/UAV identity (default: 7301)\n"
        << "  --frames <1..100000>      frames to publish (default: 20)\n"
        << "  --interval-ms <10..5000>  frame interval (default: 100)\n"
        << "  --describe                print contract without starting DDS\n"
        << "  --help                    show this help\n";
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument(argv[index]);
        if (argument == "--help") { printUsage(); std::exit(0); }
        if (argument == "--synthetic") { options.synthetic = true; continue; }
        if (argument == "--describe") { options.describe = true; continue; }
        if (index + 1 >= argc)
            throw std::runtime_error("missing value for " + argument);
        const std::uint64_t value = parseUnsigned(argv[++index], argument.c_str());
        if (argument == "--domain-id")
        {
            if (value > 230) throw std::runtime_error("--domain-id must be in [0, 230]");
            options.domain_id = static_cast<std::uint32_t>(value);
        }
        else if (argument == "--source-id")
        {
            if (value == 0 || value > (std::numeric_limits<std::uint32_t>::max)())
                throw std::runtime_error("--source-id must be a non-zero uint32");
            options.source_id = static_cast<multi_uav::core::UavId>(value);
        }
        else if (argument == "--frames")
        {
            if (value == 0 || value > 100000)
                throw std::runtime_error("--frames must be in [1, 100000]");
            options.frame_count = static_cast<std::uint32_t>(value);
        }
        else if (argument == "--interval-ms")
        {
            if (value < 10 || value > 5000)
                throw std::runtime_error("--interval-ms must be in [10, 5000]");
            options.interval_ms = static_cast<std::uint32_t>(value);
        }
        else throw std::runtime_error("unknown option: " + argument);
    }
    return options;
}

class SyntheticDetector final : public multi_uav::vision::IObjectDetector
{
public:
    bool detect(const multi_uav::vision::VisionFrame& frame,
                std::vector<multi_uav::vision::DetectionCandidate>& output) override
    {
        output.clear();
        if (frame.frame_id % 5 == 0) return true;

        multi_uav::vision::DetectionCandidate candidate;
        candidate.class_id = 1;
        candidate.confidence = 0.92;
        candidate.center_x_norm = 0.25 +
            0.1 * static_cast<double>(frame.frame_id % 5);
        candidate.center_y_norm = 0.5;
        candidate.width_norm = 0.18;
        candidate.height_norm = 0.28;
        candidate.range_m = -1.0;
        output.push_back(candidate);
        return true;
    }
};

} // namespace

int main(int argc, char** argv)
{
    try
    {
        const Options options = parseOptions(argc, argv);
        if (options.describe)
        {
            printUsage();
            return 0;
        }
        if (!options.synthetic)
            throw std::runtime_error("select --synthetic or provide a production IObjectDetector adapter");

        multi_uav::communication::ZrddsCommunication communication(options.domain_id);
        if (!communication.start(options.source_id))
            throw std::runtime_error("failed to start ZRDDS");

        SyntheticDetector detector;
        multi_uav::vision::VisionNodeConfig config;
        config.source_id = options.source_id;
        multi_uav::vision::VisionNode node(config, detector, communication);
        std::this_thread::sleep_for(std::chrono::milliseconds(400));

        for (std::uint32_t index = 1; index <= options.frame_count; ++index)
        {
            multi_uav::vision::VisionFrame frame;
            frame.frame_id = index;
            frame.capture_timestamp_ms =
                multi_uav::communication::diagnosticsWallClockMs();
            frame.width = 16;
            frame.height = 16;
            frame.channels = 3;
            frame.pixels.assign(16u * 16u * 3u,
                static_cast<std::uint8_t>(index % 256));
            const auto result = node.processFrame(frame);
            if (!result.published())
            {
                communication.stop();
                throw std::runtime_error("failed to publish synthetic frame");
            }
            std::cout << "[VISION] source=" << options.source_id
                      << " frame=" << result.frame_id
                      << " detections=" << result.detection_count << std::endl;
            std::this_thread::sleep_for(
                std::chrono::milliseconds(options.interval_ms));
        }
        communication.stop();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[VISION] " << error.what() << std::endl;
        printUsage();
        return 2;
    }
}
