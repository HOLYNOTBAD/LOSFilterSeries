#include "yolo_rknn/yolo_detector.h"
#include "postprocess.h"
#include <rknn_api.h>
#include <cmath>
#include <fstream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace yolo_rknn {
namespace {
void check(int code, const char* operation) {
  if (code != RKNN_SUCC)
    throw std::runtime_error(std::string(operation) + " failed: " + std::to_string(code));
}
struct Context {
  rknn_context value{};
  ~Context() { if (value) rknn_destroy(value); }
};
struct Output {
  rknn_context context;
  rknn_output value{};
  bool acquired{false};
  explicit Output(rknn_context ctx) : context(ctx) { value.want_float = 1; }
  ~Output() { if (acquired) rknn_outputs_release(context, 1, &value); }
};
}  // namespace

class YoloDetector::Impl {
 public:
  Impl(const std::string& file, float confidence, float nms)
      : confidence_(confidence), nms_(nms) {
    if (file.empty()) throw std::invalid_argument("YOLO model_file is empty");
    if (!std::isfinite(confidence) || !std::isfinite(nms) ||
        confidence < 0 || confidence > 1 || nms < 0 || nms > 1)
      throw std::invalid_argument("YOLO confidence/NMS threshold is invalid");
    std::ifstream stream(file, std::ios::binary | std::ios::ate);
    if (!stream) throw std::runtime_error("Cannot open RKNN model: " + file);
    const auto length = stream.tellg();
    if (length <= 0 || static_cast<uint64_t>(length) > std::numeric_limits<uint32_t>::max())
      throw std::runtime_error("Invalid RKNN model file size");
    std::vector<char> bytes(static_cast<std::size_t>(length));
    stream.seekg(0);
    if (!stream.read(bytes.data(), bytes.size()))
      throw std::runtime_error("Cannot read RKNN model: " + file);
    check(rknn_init(&context_.value, bytes.data(), bytes.size(), 0, nullptr), "rknn_init");
    rknn_input_output_num count{};
    check(rknn_query(context_.value, RKNN_QUERY_IN_OUT_NUM, &count, sizeof(count)), "query IO");
    if (count.n_input != 1 || count.n_output != 1)
      throw std::runtime_error("Expected one input and one decoded YOLOv5 output; use export_model.py");
    rknn_tensor_attr input{};
    check(rknn_query(context_.value, RKNN_QUERY_INPUT_ATTR, &input, sizeof(input)), "query input");
    if (input.n_dims != 4 || input.dims[0] != 1)
      throw std::runtime_error("Expected static batch-one image input");
    if (input.fmt == RKNN_TENSOR_NCHW && input.dims[1] == 3)
      input_size_ = cv::Size(input.dims[3], input.dims[2]);
    else if (input.fmt == RKNN_TENSOR_NHWC && input.dims[3] == 3)
      input_size_ = cv::Size(input.dims[2], input.dims[1]);
    else throw std::runtime_error("Expected three-channel NCHW/NHWC model input");
    if (input_size_.empty() || uint64_t(input_size_.width) * input_size_.height * 3 >
        std::numeric_limits<uint32_t>::max())
      throw std::runtime_error("Invalid RKNN input dimensions");
    rknn_tensor_attr output{};
    check(rknn_query(context_.value, RKNN_QUERY_OUTPUT_ATTR, &output, sizeof(output)), "query output");
    if (output.n_dims != 3 || output.dims[0] != 1 || output.dims[2] < 6)
      throw std::runtime_error("Expected decoded output [1, N, 5+classes]; use export_model.py");
    rows_ = output.dims[1];
    columns_ = output.dims[2];
    if (!rows_ || uint64_t(rows_) * columns_ != output.n_elems)
      throw std::runtime_error("Invalid RKNN output dimensions");
  }

  std::vector<DetectionBox> detect(const cv::Mat& image) {
    if (image.empty()) return {};
    std::lock_guard<std::mutex> guard(mutex_);
    cv::Mat rgb = preprocess(image, input_size_);
    rknn_input input{};
    input.buf = rgb.data;
    input.size = static_cast<uint32_t>(rgb.total() * rgb.elemSize());
    input.type = RKNN_TENSOR_UINT8;
    input.fmt = RKNN_TENSOR_NHWC;
    // pass_through=0：模型转换时嵌入的 /255 归一化由 RKNN 执行。
    check(rknn_inputs_set(context_.value, 1, &input), "rknn_inputs_set");
    check(rknn_run(context_.value, nullptr), "rknn_run");
    Output output(context_.value);
    check(rknn_outputs_get(context_.value, 1, &output.value, nullptr), "rknn_outputs_get");
    output.acquired = true;
    if (!output.value.buf || output.value.size < uint64_t(rows_) * columns_ * sizeof(float))
      throw std::runtime_error("Incomplete RKNN output buffer");
    return postprocess(static_cast<const float*>(output.value.buf), rows_, columns_,
                       input_size_, image.size(), confidence_, nms_);
  }
 private:
  Context context_;
  cv::Size input_size_;
  std::size_t rows_{}, columns_{};
  float confidence_, nms_;
  std::mutex mutex_;
};

YoloDetector::YoloDetector(const std::string& model_file, float confidence, float nms)
    : impl_(new Impl(model_file, confidence, nms)) {}
YoloDetector::~YoloDetector() = default;
std::vector<DetectionBox> YoloDetector::detect(const cv::Mat& image) { return impl_->detect(image); }
const char* YoloDetector::platformName() const { return "RK3588/RKNN"; }
}  // namespace yolo_rknn
