#include "lodestar/filter.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <stdexcept>

namespace lodestar::detail {
Correction schmidt(const Matrix& P, const Vector& error, const NormalEquations& eq, int fixed_dim) {
    // Exact clones make the augmented P positive semidefinite. Work on its
    // range, without P.inverse(), arbitrary jitter or a dense innovation S.
    // K = B H^T C^-1, B = L (I + L^T H^T C^-1 H L)^-1 L^T, P = L L^T.
    const int n = static_cast<int>(P.rows());
    const Matrix I = Matrix::Identity(n,n);
    Eigen::SelfAdjointEigenSolver<Matrix> decomp(P);
    if (decomp.info()!=Eigen::Success || !P.allFinite() ||
        decomp.eigenvalues().minCoeff() < -1e-9*std::max(1.,P.diagonal().maxCoeff()))
        throw std::runtime_error("Indefinite or nonfinite prior");
    const Matrix L = decomp.eigenvectors()*decomp.eigenvalues().cwiseMax(0.).cwiseSqrt().asDiagonal();
    const Matrix system = I + L.transpose()*eq.info*L;
    Eigen::LLT<Matrix> chol(system);
    if (chol.info()!=Eigen::Success) throw std::runtime_error("Kalman solve failed");
    Matrix B = L*chol.solve(L.transpose());
    // (10) Mask gain rows AFTER the joint solve. Its columns include fixed states.
    B.bottomRows(fixed_dim).setZero();
    const Matrix A = I - B*eq.info;
    Correction out;
    out.delta = -B*eq.grad - A*error; // error is J^-1 (x_iter boxminus x_prior)
    out.delta.tail(fixed_dim).setZero();
    // (5) Joseph form, exactly equivalent to using K C K^T.
    Matrix post = A*P*A.transpose()+B*eq.info*B.transpose();
    out.covariance = .5*(post+post.transpose());
    out.covariance.bottomRightCorner(fixed_dim,fixed_dim) = P.bottomRightCorner(fixed_dim,fixed_dim);
    if (!out.delta.allFinite() || !out.covariance.allFinite())
        throw std::runtime_error("Nonfinite Schmidt update");
    return out;
}
} // namespace lodestar::detail
