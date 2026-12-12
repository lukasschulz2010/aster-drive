#pragma once
// C = alpha * op(A) * op(B) + beta * C, all row-major. op(X) is X transposed when its flag is
// set. op(A) is M x K, op(B) is K x N, C is M x N. Uses Accelerate's BLAS on a Mac (many times
// faster), plain loops elsewhere.
void gemm(bool transA, bool transB, int M, int N, int K, float alpha, const float* A, const float* B, float beta,
          float* C);
void gemm(bool transA, bool transB, int M, int N, int K, double alpha, const double* A, const double* B, double beta,
          double* C);
const char* gemmBackend();
