#include "gemm.hpp"
#include <algorithm>
#ifdef FSD_HAVE_ACCELERATE
#include <Accelerate/Accelerate.h>
#endif

namespace {
// The guide's plain triple loop, ordered so the innermost loop walks memory in order.
template <class T>
void gemmLoops(bool ta, bool tb, int M, int N, int K, T alpha, const T* A, const T* B, T beta, T* C) {
  if (beta == T(0))
    std::fill(C, C + size_t(M) * N, T(0));
  else if (beta != T(1))
    for (size_t i = 0; i < size_t(M) * N; ++i) C[i] *= beta;
  if (!ta && !tb) {
    for (int i = 0; i < M; ++i)
      for (int k = 0; k < K; ++k) {
        T a = alpha * A[size_t(i) * K + k];
        const T* b = B + size_t(k) * N;
        T* c = C + size_t(i) * N;
        for (int j = 0; j < N; ++j) c[j] += a * b[j];
      }
  } else if (ta && !tb) {  // A stored K x M
    for (int k = 0; k < K; ++k)
      for (int i = 0; i < M; ++i) {
        T a = alpha * A[size_t(k) * M + i];
        const T* b = B + size_t(k) * N;
        T* c = C + size_t(i) * N;
        for (int j = 0; j < N; ++j) c[j] += a * b[j];
      }
  } else if (!ta && tb) {  // B stored N x K
    for (int i = 0; i < M; ++i)
      for (int j = 0; j < N; ++j) {
        const T* a = A + size_t(i) * K;
        const T* b = B + size_t(j) * K;
        T s = 0;
        for (int k = 0; k < K; ++k) s += a[k] * b[k];
        C[size_t(i) * N + j] += alpha * s;
      }
  } else {
    for (int i = 0; i < M; ++i)
      for (int j = 0; j < N; ++j) {
        T s = 0;
        for (int k = 0; k < K; ++k) s += A[size_t(k) * M + i] * B[size_t(j) * K + k];
        C[size_t(i) * N + j] += alpha * s;
      }
  }
}
}  // namespace

void gemm(bool ta, bool tb, int M, int N, int K, float alpha, const float* A, const float* B, float beta, float* C) {
#ifdef FSD_HAVE_ACCELERATE
  cblas_sgemm(CblasRowMajor, ta ? CblasTrans : CblasNoTrans, tb ? CblasTrans : CblasNoTrans, M, N, K, alpha, A,
              ta ? M : K, B, tb ? K : N, beta, C, N);
#else
  gemmLoops(ta, tb, M, N, K, alpha, A, B, beta, C);
#endif
}

void gemm(bool ta, bool tb, int M, int N, int K, double alpha, const double* A, const double* B, double beta,
          double* C) {
#ifdef FSD_HAVE_ACCELERATE
  cblas_dgemm(CblasRowMajor, ta ? CblasTrans : CblasNoTrans, tb ? CblasTrans : CblasNoTrans, M, N, K, alpha, A,
              ta ? M : K, B, tb ? K : N, beta, C, N);
#else
  gemmLoops(ta, tb, M, N, K, alpha, A, B, beta, C);
#endif
}

const char* gemmBackend() {
#ifdef FSD_HAVE_ACCELERATE
  return "Accelerate (cblas_sgemm)";
#else
  return "plain loops";
#endif
}
