// 仅供主机测试：模拟 RKNN C API 的生命周期与输出，不执行模型推理。
#include <rknn_api.h>
#include <cstring>

extern "C" {
int mock_contexts = 0;
int mock_outputs = 0;
int mock_failure = 0;
int mock_runs = 0;

int rknn_init(rknn_context* context, void*, uint32_t, uint32_t, rknn_init_extend*) {
  *context = 1;
  ++mock_contexts;
  return 0;
}
int rknn_destroy(rknn_context) { --mock_contexts; return 0; }
int rknn_query(rknn_context, rknn_query_cmd cmd, void* info, uint32_t) {
  if (mock_failure == 1) return -1;
  if (cmd == RKNN_QUERY_IN_OUT_NUM) {
    auto* count = static_cast<rknn_input_output_num*>(info);
    count->n_input = count->n_output = 1;
  } else {
    auto* attr = static_cast<rknn_tensor_attr*>(info);
    if (cmd == RKNN_QUERY_INPUT_ATTR) {
      attr->n_dims = 4;
      attr->fmt = RKNN_TENSOR_NCHW;
      attr->dims[0] = 1; attr->dims[1] = 3;
      attr->dims[2] = 480; attr->dims[3] = 640;
      attr->n_elems = 3 * 480 * 640;
    } else {
      attr->n_dims = 3;
      attr->dims[0] = 1; attr->dims[1] = 1; attr->dims[2] = 6;
      attr->n_elems = 6;
    }
  }
  return 0;
}
int rknn_inputs_set(rknn_context, uint32_t count, rknn_input* input) {
  if (count != 1 || input->type != RKNN_TENSOR_UINT8 ||
      input->fmt != RKNN_TENSOR_NHWC || input->size != 640 * 480 * 3 ||
      input->pass_through != 0) return -1;
  return 0;
}
int rknn_run(rknn_context, rknn_run_extend*) {
  ++mock_runs;
  return mock_failure == 2 ? -1 : 0;
}
int rknn_outputs_get(rknn_context, uint32_t, rknn_output* output, rknn_output_extend*) {
  static float prediction[] = {320,240,320,160,0.9F,0.9F};
  if (mock_failure == 3) return -1;
  if (!output->want_float) return -1;
  output->buf = prediction;
  output->size = mock_failure == 4 ? 1 : sizeof(prediction);
  ++mock_outputs;
  return 0;
}
int rknn_outputs_release(rknn_context, uint32_t, rknn_output*) {
  --mock_outputs;
  return 0;
}
}
