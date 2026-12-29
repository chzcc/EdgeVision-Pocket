#include "inference/bpu_yolo_pose.hpp"

#include <dnn/hb_dnn.h>
#include <dnn/hb_sys.h>

#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <utility>

namespace pocket::inference {
namespace {
using Clock = std::chrono::steady_clock;

double ms(Clock::time_point from, Clock::time_point to) {
    return std::chrono::duration<double, std::milli>(to - from).count();
}

void check(const char* stage, int code) {
    if (code != 0) throw std::runtime_error(std::string(stage) + " rc=" + std::to_string(code));
}

void cleanup(const char* stage, int code) noexcept {
    if (code != 0) std::fprintf(stderr, "%s rc=%d\n", stage, code);
}

bool matches(const hbDNNTensorShape& shape, const std::array<int, 4>& expected) {
    if (shape.numDimensions != 4) return false;
    for (int axis = 0; axis < 4; ++axis) {
        if (shape.dimensionSize[axis] != expected[axis]) return false;
    }
    return true;
}

struct Task {
    hbDNNTaskHandle_t handle = nullptr;
    bool* dma_in_flight = nullptr;
    bool wait_ok = false;
    ~Task() {
        if (!handle) return;
        const auto h = std::exchange(handle, nullptr);
        const int rc = hbDNNReleaseTask(h);
        cleanup("hbDNNReleaseTask", rc);
        if (dma_in_flight && (wait_ok || rc == 0)) *dma_in_flight = false;
    }
    void release() {
        const auto h = std::exchange(handle, nullptr);
        const int rc = hbDNNReleaseTask(h);
        if (dma_in_flight && (wait_ok || rc == 0)) *dma_in_flight = false;
        check("hbDNNReleaseTask", rc);
    }
};

}  // namespace

struct BpuYoloPoseDetector::Impl {
    hbPackedDNNHandle_t packed = nullptr;
    hbDNNHandle_t model = nullptr;  // Owned by packed.
    hbDNNTensor input{};
    std::array<hbDNNTensor, 9> outputs{};
    std::array<std::size_t, 9> order{};
    bool dma_in_flight = false;
    YoloPosePostProcess postprocess;

    explicit Impl(float score_threshold) : postprocess(score_threshold) {}

    ~Impl() {
        if (dma_in_flight) {
            std::fprintf(stderr, "bpu_yolo_pose: skipping tensor/model free while BPU DMA may still be in flight\n");
            return;
        }
        for (auto& output : outputs) free_tensor(output);
        free_tensor(input);
        if (packed) cleanup("hbDNNRelease", hbDNNRelease(packed));
    }

    static void free_tensor(hbDNNTensor& tensor) {
        if (tensor.sysMem[0].virAddr) cleanup("hbSysFreeMem", hbSysFreeMem(&tensor.sysMem[0]));
    }

    void init(const std::string& model_path) {
        const char* file = model_path.c_str();
        check("hbDNNInitializeFromFiles", hbDNNInitializeFromFiles(&packed, &file, 1));
        const char** names = nullptr;
        int count = 0;
        check("hbDNNGetModelNameList", hbDNNGetModelNameList(&names, &count, packed));
        if (count != 1) throw std::runtime_error("expected one packed model");
        check("hbDNNGetModelHandle", hbDNNGetModelHandle(&model, packed, names[0]));
        check("hbDNNGetInputCount", hbDNNGetInputCount(&count, model));
        if (count != 1) throw std::runtime_error("expected one NV12 input");
        auto& property = input.properties;
        check("hbDNNGetInputTensorProperties", hbDNNGetInputTensorProperties(&property, model, 0));
        const std::array<int, 4> input_shape{1, 3, yolo_side, yolo_side};
        if (property.tensorType != HB_DNN_IMG_TYPE_NV12 || property.tensorLayout != HB_DNN_LAYOUT_NCHW ||
            property.quantiType != NONE || !matches(property.validShape, input_shape) ||
            !matches(property.alignedShape, input_shape) ||
            property.alignedByteSize != static_cast<int>(yolo_input_bytes)) {
            throw std::runtime_error("unexpected 640x640 NV12 input layout");
        }
        check("allocate input", hbSysAllocCachedMem(&input.sysMem[0], yolo_input_bytes));
        init_letterbox_nv12_padding_640x640(static_cast<std::uint8_t*>(input.sysMem[0].virAddr),
                                           yolo_input_bytes);
        check("input padding cache clean", hbSysFlushMem(&input.sysMem[0], HB_SYS_MEM_CACHE_CLEAN));
        check("hbDNNGetOutputCount", hbDNNGetOutputCount(&count, model));
        if (count != static_cast<int>(outputs.size())) throw std::runtime_error("expected nine pose outputs");
        std::array<bool, 9> seen{};
        for (int index = 0; index < count; ++index) {
            auto& output = outputs[index];
            auto& props = output.properties;
            check("hbDNNGetOutputTensorProperties", hbDNNGetOutputTensorProperties(&props, model, index));
            std::size_t expected = 0;
            while (expected < seen.size() && !matches(props.validShape, yolo_pose_output_shapes[expected])) {
                ++expected;
            }
            if (expected == seen.size() || seen[expected]) throw std::runtime_error("unexpected output shape");
            const auto& shape = yolo_pose_output_shapes[expected];
            PoseTensorLayout layout = PoseTensorLayout::unsupported;
            if (props.tensorLayout == HB_DNN_LAYOUT_NHWC) layout = PoseTensorLayout::nhwc;
            if (props.tensorLayout == HB_DNN_LAYOUT_NCHW) layout = PoseTensorLayout::nchw;
            std::array<int, 4> strides{};
            for (std::size_t axis = 0; axis < strides.size(); ++axis) strides[axis] = props.stride[axis];
            const int bytes = props.alignedByteSize;
            if (props.tensorType != HB_DNN_TENSOR_TYPE_F32 || props.quantiType != NONE ||
                !matches(props.alignedShape, shape) || !dense_pose_output(expected, layout, strides, bytes)) {
                throw std::runtime_error("expected dense, unquantized float32 pose output");
            }
            check("allocate output", hbSysAllocCachedMem(&output.sysMem[0], bytes));
            seen[expected] = true;
            order[expected] = static_cast<std::size_t>(index);
        }
    }
};

BpuYoloPoseDetector::BpuYoloPoseDetector(const std::string& model_path, float score_threshold)
    : impl_(std::make_unique<Impl>(score_threshold)) {
    impl_->init(model_path);
}

BpuYoloPoseDetector::~BpuYoloPoseDetector() = default;

BpuYoloPoseResult BpuYoloPoseDetector::detect(Nv12View frame, bool rotate_180) {
    BpuYoloPoseResult result;
    const auto timings = detect_into(frame, result.detections, rotate_180);
    result.letterbox_ms = timings.letterbox_ms;
    result.infer_ms = timings.infer_ms;
    result.postprocess_ms = timings.postprocess_ms;
    return result;
}

BpuYoloPoseTimings BpuYoloPoseDetector::detect_into(Nv12View frame, std::vector<PoseDetection>& out,
                                                 bool rotate_180) {
    out.clear();
    if (impl_->dma_in_flight) {
        throw std::runtime_error("previous BPU task did not finish");
    }
    const auto start = Clock::now();
    auto& input = impl_->input;
    auto* pixels = static_cast<std::uint8_t*>(input.sysMem[0].virAddr);
    const bool copied = rotate_180
        ? copy_nv12_640x360_rotated180_into_letterbox_640x640(frame, pixels, yolo_input_bytes)
        : copy_nv12_640x360_into_letterbox_640x640(frame, pixels, yolo_input_bytes);
    if (!copied) {
        throw std::runtime_error("invalid detection NV12 frame");
    }
    const auto padded = Clock::now();
    check("input cache clean", hbSysFlushMem(&input.sysMem[0], HB_SYS_MEM_CACHE_CLEAN));
    Task task;
    hbDNNTensor* outputs = impl_->outputs.data();
    hbDNNInferCtrlParam controls{};
    HB_DNN_INITIALIZE_INFER_CTRL_PARAM(&controls);
    controls.bpuCoreId = HB_BPU_CORE_0;
    const int infer_rc = hbDNNInfer(&task.handle, &outputs, &input, impl_->model, &controls);
    // Guard memory even if the SDK reports failure after creating a task handle.
    impl_->dma_in_flight = task.handle != nullptr;
    task.dma_in_flight = &impl_->dma_in_flight;
    check("hbDNNInfer", infer_rc);
    if (!task.handle) throw std::runtime_error("missing BPU task handle");
    check("hbDNNWaitTaskDone", hbDNNWaitTaskDone(task.handle, 1000));
    task.wait_ok = true;
    std::array<YoloTensorView, 9> views{};
    if (outputs != impl_->outputs.data()) throw std::runtime_error("unexpected SDK output storage");
    for (std::size_t index = 0; index < views.size(); ++index) {
        auto& tensor = outputs[impl_->order[index]];
        check("output cache invalidate", hbSysFlushMem(&tensor.sysMem[0], HB_SYS_MEM_CACHE_INVALIDATE));
        views[index] = {static_cast<const float*>(tensor.sysMem[0].virAddr),
                        static_cast<std::size_t>(tensor.properties.alignedByteSize) / sizeof(float),
                        yolo_pose_output_shapes[index]};
    }
    task.release();
    const auto inferred = Clock::now();
    if (impl_->postprocess.decode_into(views, out) != YoloPoseResult::Status::ok)
        throw std::runtime_error("invalid YOLO output");
    return {ms(start, padded), ms(padded, inferred), ms(inferred, Clock::now())};
}

}  // namespace pocket::inference
