#include "detect.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <utility>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/utilities.hpp>
#define TDT_INFO(msg) std::cout << msg << std::endl
#define MAX_CARS 12
#define MAX_ARMORS 20
namespace tdt_radar {
unsigned int count_img = 0;

int getColor(cv::Mat& img)
{
    std::vector<cv::Mat> channels;
    cv::split(img, channels);
    cv::Mat    blueMinusRed = channels[0] - channels[2];
    cv::Mat    redMinusBlue = channels[2] - channels[0];
    cv::Scalar avgBlueMinusRed = cv::mean(blueMinusRed);
    cv::Scalar avgRedMinusBlue = cv::mean(redMinusBlue);
    cv::Scalar avgGreen = cv::mean(channels[1]);
    if (avgBlueMinusRed[0] > avgRedMinusBlue[0]) {
        return 0;
    } else {
        return 2;
    }
}

bool isRectInside(const cv::Rect& small, const cv::Rect& big)
{
    bool topLeftInside = big.contains(small.tl());
    bool topRightInside =
        big.contains(cv::Point(small.x + small.width, small.y));
    bool bottomLeftInside =
        big.contains(cv::Point(small.x, small.y + small.height));
    bool bottomRightInside = big.contains(
        cv::Point(small.x + small.width, small.y + small.height));
    return (topLeftInside && topRightInside && bottomLeftInside &&
            bottomRightInside);
}

bool isBoxInside(const yolo::Box& small, const yolo::Box& big)
{
    cv::Rect small_rect(small.left, small.top, small.right - small.left,
                        small.bottom - small.top);
    cv::Rect big_rect(big.left, big.top, big.right - big.left,
                      big.bottom - big.top);
    return isRectInside(small_rect, big_rect);
}

static cv::Rect getSafeRect(const cv::Mat& image, const cv::Rect& rect)
{
    return rect & cv::Rect(0, 0, image.cols, image.rows);
}

static cv::Rect armorRect(const cv::Mat& image, const Car& car, const yolo::Box& armor)
{
    return getSafeRect(image, cv::Rect(
        car.car_rect.x + armor.left, car.car_rect.y + armor.top,
        armor.right - armor.left, armor.bottom - armor.top));
}

static cv::Point2f rectCenter(const cv::Rect& rect)
{
    return {rect.x + rect.width * 0.5f, rect.y + rect.height * 0.5f};
}

static float carRectMatchScore(const cv::Rect& current, const cv::Rect& previous)
{
    const float area_ratio = static_cast<float>(current.area()) / previous.area();
    if (area_ratio < 0.5f || area_ratio > 2.0f)
    {
        return -1.0f;
    }

    const float overlap = static_cast<float>((current & previous).area());
    const float iou = overlap / (current.area() + previous.area() - overlap);
    const auto current_center = rectCenter(current);
    const auto previous_center = rectCenter(previous);
    const float distance = std::hypot(current_center.x - previous_center.x,
                                      current_center.y - previous_center.y);
    const float diagonal = std::max(
        std::hypot(static_cast<float>(current.width), static_cast<float>(current.height)),
        std::hypot(static_cast<float>(previous.width), static_cast<float>(previous.height)));
    const float center_limit = 0.75f * diagonal;
    if (iou <= 0.25f && distance > center_limit)
    {
        return -1.0f;
    }

    return iou + std::max(0.0f, 1.0f - distance / std::max(1.0f, center_limit));
}

Detect::Detect(const rclcpp::NodeOptions& node_options)
    : Node("radar_detect_node", node_options)
{
    rcl_interfaces::msg::ParameterDescriptor car_model_descriptor;
    car_model_descriptor.read_only = true;
    const auto car_model = this->declare_parameter<std::string>(
        "car_model", "tdt", car_model_descriptor);
    if (car_model != "tdt" && car_model != "whu")
    {
        throw std::invalid_argument("car_model must be tdt or whu: " +
                                    car_model);
    }
    const bool use_whu_model = car_model == "whu";

    // 使用system函数调用nvidia-smi命令
    std::cout << "Checking CUDA with nvidia-smi...\n";
    if (system("nvidia-smi") == 0)
    {
        RCLCPP_INFO(this->get_logger(), "CUDA is available.");
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "CUDA is not available. Exiting.");
        rclcpp::shutdown();
    }
    cv::FileStorage fs;
    fs.open("./config/detect_params.yaml", cv::FileStorage::READ);
    fs["yolo_path"] >> yolo_path;
    fs["armor_path"] >> armor_path;
    fs["classify_path"] >> classify_path;
    fs.release();
    if (use_whu_model)
    {
        yolo_path = "model/TensorRT/car_merged_200_fp16.engine";
    }

    cv::FileStorage lock_fs("./config/lock_config.yaml", cv::FileStorage::READ);
    if (!lock_fs.isOpened())
    {
        RCLCPP_WARN(this->get_logger(), "Cannot open lock_config.yaml, image compression disabled.");
    }
    else
    {
        lock_fs["compress_detect_image"] >> compress_detect_image_;
        lock_fs["draw_detect_image"] >> draw_detect_image_;
        lock_fs.release();
    }
    RCLCPP_INFO(this->get_logger(), "compress_detect_image: %d, draw_detect_image: %d", compress_detect_image_, draw_detect_image_);

    std::ifstream file1(yolo_path.c_str());
    if (!file1.good())
    {
        const char* command = use_whu_model
            ? "python3 src/utils/onnx2trt.py "
              "--onnx=model/ONNX/car_merged_200.onnx "
              "--saveEngine=model/TensorRT/car_merged_200_fp16.engine "
              "--fixedFp16"
            : "python3 src/utils/onnx2trt.py "
              "--onnx=model/ONNX/RM2025.onnx "
              "--saveEngine=model/TensorRT/yolo.engine "
              "--minBatch 1 "
              "--optBatch 1 "
              "--maxBatch 2 "
              "--Shape=1280x1280 "
              "--input_name=images";
        if (system(command) != 0)
        {
            throw std::runtime_error("Failed to build car engine: " +
                                     yolo_path);
        }
    }

    const yolo::Type car_type =
        use_whu_model ? yolo::Type::V26 : yolo::Type::V8;
    const float car_confidence = use_whu_model ? 0.45f : 0.65f;
    const float car_nms = use_whu_model ? 0.35f : 0.45f;
    this->yolo = yolo::load(yolo_path, car_type, car_confidence, car_nms);
    if (!this->yolo)
    {
        throw std::runtime_error("Failed to load car engine: " + yolo_path);
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %s car model from %s",
                car_model.c_str(), yolo_path.c_str());

    std::ifstream file2(armor_path.c_str());
    if (!file2.good())
    {
        system("python3 src/utils/onnx2trt.py "
               "--onnx=model/ONNX/armor_yolo.onnx "
               "--saveEngine=model/TensorRT/armor_yolo.engine "
               "--minBatch 1 "
               "--optBatch 5 "
               "--maxBatch 12 "
               "--Shape=192x192 "
               "--input_name=images");
    }
    else
    {
        TDT_INFO("Load armor_yolo engine!");
    }
    std::ifstream file3(classify_path.c_str());
    if (!file3.good())
    {
        system("python3 src/utils/onnx2trt.py "
               "--onnx=model/ONNX/classify.onnx "
               "--saveEngine=model/TensorRT/classify.engine "
               "--minBatch 1 "
               "--optBatch 10 "
               "--maxBatch 20 "
               "--Shape=224x224 "
               "--input_name=input");
    }
    else
    {
        TDT_INFO("Load classify engine!");
    }
    std::cout << "yolo_path:" << yolo_path << "\n";
    std::cout << "armor_path:" << armor_path << "\n";
    std::cout << "classify_path:" << classify_path << "\n";
    // this->densenet121 = new
    // densenet121::densenet121_classifier("model/densenet.engine");
    this->classifier =
        classify::load(classify_path, classify::Type::densenet121);
    TDT_INFO("Load classify engine success!");

    this->armor_yolo = yolo::load(armor_path, yolo::Type::V8, 0.4f, 0.45f);
    TDT_INFO("Load armor_yolo engine success!");
    semantic_carry_ms_ = this->declare_parameter<int>("semantic_carry_ms", 500);
    image_sub = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera0_rect/image", rclcpp::SensorDataQoS(),
            std::bind(&Detect::callback, this, std::placeholders::_1));
    pub = this->create_publisher<vision_interface::msg::DetectResult>(
        "detect_result", rclcpp::SensorDataQoS());
    if (compress_detect_image_)
    {
        compressed_image_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>("compressed_image", rclcpp::SensorDataQoS().keep_last(1));
        compress_running_.store(true, std::memory_order_release);
        compress_thread_ = std::thread(&Detect::compressLoop, this);
    }
    RCLCPP_INFO(this->get_logger(), "Detect node has been started.");
}

void Detect::callback(const std::shared_ptr<sensor_msgs::msg::Image> msg)
{
    // std::cout << msg->header.stamp.sec << "." << msg->header.stamp.nanosec
    //           << std::endl;
    std::chrono::steady_clock::time_point begin =
        std::chrono::steady_clock::now();
    // std::cout << "Detecting..." << std::endl;
    TDT_INFO("Detect!");
    auto        img = cv_bridge::toCvShare(msg, "bgr8")->image;
    CompressTask compress_task;
    compress_task.image = msg;

    tdt_radar::Image image(img.data, img.cols, img.rows);

    auto result = yolo->forward(image);

    constexpr float car_confidence_threshold = 0.65f;
    constexpr float min_car_box_side         = 2.0f;
    constexpr int   min_car_roi_area         = 10 * 10;
    const float     image_width              = static_cast<float>(img.cols);
    const float     image_height             = static_cast<float>(img.rows);

    std::vector<Car> cars;
    cars.reserve(result.size());
    for (const auto& box : result)
    {
        if ((box.class_label != 0 && box.class_label != 1) ||
            !std::isfinite(box.confidence) ||
            box.confidence < car_confidence_threshold)
        {
            continue;
        }

        if (!std::isfinite(box.left) || !std::isfinite(box.top) ||
            !std::isfinite(box.right) || !std::isfinite(box.bottom) ||
            box.right - box.left <= min_car_box_side ||
            box.bottom - box.top <= min_car_box_side)
        {
            continue;
        }

        const float left   = std::clamp(box.left, 0.0f, image_width);
        const float top    = std::clamp(box.top, 0.0f, image_height);
        const float right  = std::clamp(box.right, 0.0f, image_width);
        const float bottom = std::clamp(box.bottom, 0.0f, image_height);
        cv::Rect    temp_car_rect(left, top, right - left, bottom - top);
        if (temp_car_rect.area() < min_car_roi_area)
        {
            continue;
        }

        Car car;
        car.car = box;
        car.car_rect = temp_car_rect;
        cars.push_back(std::move(car));
    }

    if (cars.empty())
    {
        RCLCPP_INFO(this->get_logger(), "No Car!");
        scheduleCompress(std::move(compress_task));
        return;
    }

    std::sort(cars.begin(), cars.end(),
              [](const Car& a, const Car& b)
              {
                  return a.car.confidence > b.car.confidence;
              });
    if (cars.size() > MAX_CARS)
    {
        cars.resize(MAX_CARS);
    }

    std::vector<tdt_radar::Image> images;
    std::vector<cv::Mat>          car_imgs;
    car_imgs.reserve(cars.size());
    images.reserve(cars.size());
    for (const auto& car : cars)
    {
        auto car_img = img(car.car_rect);
        car_imgs.push_back(car_img.clone());
    }
    for (auto& car_img : car_imgs)
    {
        auto car_image =
            tdt_radar::Image(car_img.data, car_img.cols, car_img.rows);
        images.push_back(car_image);
    }

    auto armor_boxes = armor_yolo->forwards(images);
    for (size_t i = 0; i < std::min(cars.size(), armor_boxes.size()); ++i)
    {
        cars[i].armors = std::move(armor_boxes[i]);
    }

    struct ArmorCrop
    {
        yolo::Box* box;
        cv::Rect rect;
        cv::Mat image;
    };
    std::vector<ArmorCrop> armor_crops;
    for (auto& car : cars)
    {
        for (auto& armor : car.armors)
        {
            armor.class_label = 0;
            const auto rect = armorRect(img, car, armor);
            if (!rect.empty())
            {
                armor_crops.push_back({&armor, rect, img(rect).clone()});
            }
        }
    }
    if (!armor_crops.empty())
    {
        std::vector<classify::Image> armor_images;
        for (const auto& crop : armor_crops)
        {
            armor_images.emplace_back(crop.image.data, crop.image.cols, crop.image.rows);
        }

        const auto armor_numbers = classifier->forwards(armor_images);
        for (size_t i = 0; i < std::min(armor_crops.size(), armor_numbers.size()); ++i)
        {
            const auto& crop = armor_crops[i];
            crop.box->class_label = armor_numbers[i];
            if (draw_detect_image_)
            {
                compress_task.texts.push_back({
                    std::to_string(armor_numbers[i]), crop.rect.tl(), 1.0,
                    cv::Scalar(255, 255, 255), 2});
            }
        }
    }

    vision_interface::msg::DetectResult detect_result;
    rclcpp::Time frame_stamp(msg->header.stamp);
    if (frame_stamp.nanoseconds() == 0)
    {
        frame_stamp = now();
    }

    const auto write_center = [&detect_result](const Car& car)
    {
        const auto index = static_cast<size_t>(car.number - 1);
        auto& x = car.color == 0 ? detect_result.blue_x : detect_result.red_x;
        auto& y = car.color == 0 ? detect_result.blue_y : detect_result.red_y;
        x[index] = car.center.x;
        y[index] = car.center.y;
    };

    constexpr float armor_y_alpha = 0.35f;
    const int slot_count = static_cast<int>(detect_result.blue_x.size());
    for (auto& car : cars)
    {
        const yolo::Box* best_armor = nullptr;
        float armor_y_sum = 0.0f;
        int armor_count = 0;
        for (const auto& armor : car.armors)
        {
            if (armor.class_label <= 0 || armor.class_label == 5 || armor.class_label > slot_count)
            {
                continue;
            }
            armor_y_sum += car.car_rect.y + (armor.top + armor.bottom) * 0.5f;
            ++armor_count;
            if (best_armor == nullptr || armor.confidence > best_armor->confidence)
            {
                best_armor = &armor;
            }
        }
        if (best_armor == nullptr)
        {
            continue;
        }

        auto armor_image = img(armorRect(img, car, *best_armor));
        car.color = getColor(armor_image);
        car.number = best_armor->class_label;
        auto& observations = car.color == 0 ? blue_ground_observations_ : red_ground_observations_;
        auto& observation = observations[car.number - 1];

        car.center = rectCenter(car.car_rect);
        car.center.y = armor_y_sum / static_cast<float>(armor_count);
        if (observation.filtered_y && frame_stamp >= observation.last_armor_stamp)
        {
            car.center.y = armor_y_alpha * car.center.y + (1.0f - armor_y_alpha) * *observation.filtered_y;
        }
        observation = {car.car_rect, frame_stamp, car.center.y};
        write_center(car);
    }

    bool carried_detection = false;
    if (semantic_carry_ms_ > 0)
    {
        // Use only slots left empty by the current frame's armor classifications.
        for (auto& car : cars)
        {
            if (car.number != 0)
            {
                continue;
            }
            float best_score = -1.0f;
            for (const int color : {0, 2})
            {
                const auto& observations = color == 0 ? blue_ground_observations_ : red_ground_observations_;
                const auto& x = color == 0 ? detect_result.blue_x : detect_result.red_x;
                for (size_t i = 0; i < observations.size(); ++i)
                {
                    const auto& observation = observations[i];
                    if (!observation.filtered_y || x[i] != 0.0f)
                    {
                        continue;
                    }
                    const double age_ms = (frame_stamp - observation.last_armor_stamp).seconds() * 1000.0;
                    if (age_ms < 0.0 || age_ms > semantic_carry_ms_)
                    {
                        continue;
                    }
                    const float score = carRectMatchScore(car.car_rect, observation.car_rect);
                    if (score > best_score)
                    {
                        best_score = score;
                        car.color = color;
                        car.number = static_cast<int>(i) + 1;
                    }
                }
            }
            if (car.number != 0)
            {
                car.center = rectCenter(car.car_rect);
                write_center(car);
                carried_detection = true;
            }
        }
    }

    if (draw_detect_image_)
    {
        for (const auto& car : cars)
        {
            cv::Scalar color(255, 255, 255);
            if (car.number != 0)
            {
                color = car.color == 0 ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 0, 255);
                compress_task.texts.push_back({
                    std::to_string(car.car.confidence), car.car_rect.tl(), 1.0,
                    cv::Scalar(255, 255, 255), 2});
            }
            compress_task.rectangles.push_back({car.car_rect, color, 2});
        }
    }

    if (!armor_crops.empty() || carried_detection)
    {
        detect_result.header.stamp = msg->header.stamp;
        pub->publish(detect_result);
    }
    std::chrono::steady_clock::time_point end =
        std::chrono::steady_clock::now();
    std::chrono::duration<double> time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(end -
                                                                  begin);
    // RCLCPP_INFO(this->get_logger(), "Time used: %fms",
    // time_used.count()*1000);
    // std::cout << "Detect Time: " << time_used.count() * 1000 << "ms"
    //           << std::endl;
    
    scheduleCompress(std::move(compress_task));
}


}  // namespace tdt_radar
RCLCPP_COMPONENTS_REGISTER_NODE(tdt_radar::Detect)
