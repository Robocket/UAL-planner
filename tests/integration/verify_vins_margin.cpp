// Exercise the actual backend object, including pose local dimensions and
// rank-deficient eliminated blocks. Compare normal equations, not eigenvector signs.
#include "factor/marginalization_factor.h"
#include <iostream>
#include <stdexcept>

using Eigen::MatrixXd;
using Eigen::VectorXd;
using Rows = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

struct LinearFactor : ceres::CostFunction {
    MatrixXd J;
    VectorXd r;
    LinearFactor(const MatrixXd& j, const VectorXd& v) : J(j), r(v) {
        *mutable_parameter_block_sizes() = {7, 1, 7, 2};
        set_num_residuals(r.size());
    }
    bool Evaluate(double const* const*, double* residuals, double** jacobians) const override {
        Eigen::Map<VectorXd>(residuals, r.size()) = r;
        if (!jacobians) return true;
        int col = 0;
        for (int i = 0; i < 4; ++i) {
            const int width = parameter_block_sizes()[i];
            const int local = width == 7 ? 6 : width;
            if (jacobians[i]) {
                Eigen::Map<Rows> dst(jacobians[i], r.size(), width);
                dst.setConstant(999.0);  // ambient column must be ignored
                dst.leftCols(local) = J.middleCols(col,local);
            }
            col += local;
        }
        return true;
    }
};

int main() {
    for (int count : {1, 2, 7}) for (double scale : {1.0, 0.0, 1e-6}) {
        double a[7]{}, b[1]{}, c[7]{}, d[2]{};
        MarginalizationInfo prior;
        MatrixXd J = MatrixXd::Random(24*count, 15);
        VectorXd r = VectorXd::Random(J.rows());
        // Orthogonal eliminated columns make the reference projection explicit.
        J.leftCols(7).setZero();
        J.topLeftCorner(7,7).setIdentity();
        J(6,6) = scale;
        for (int i=0; i<count; ++i) {
            auto* cost = new LinearFactor(J.middleRows(i*24,24), r.segment(i*24,24));
            prior.addResidualBlockInfo(new ResidualBlockInfo(cost,nullptr,{a,b,c,d},{0,1}));
        }
        prior.preMarginalize();
        prior.marginalize();
        if (!prior.valid || prior.m!=7 || prior.n!=8) return 1;
        MatrixXd keep(J.rows(),8);
        keep.middleCols(prior.parameter_block_idx.at(reinterpret_cast<long>(c))-7,6) = J.middleCols(7,6);
        keep.middleCols(prior.parameter_block_idx.at(reinterpret_cast<long>(d))-7,2) = J.rightCols(2);
        keep.topRows(scale==1.0 ? 7 : 6).setZero();
        const auto& L = prior.linearized_jacobians;
        const double herr = (L.transpose()*L - keep.transpose()*keep).norm();
        const double gerr = (L.transpose()*prior.linearized_residuals - keep.transpose()*r).norm();
        std::cout << count << " factors, scale " << scale << ", H " << herr << ", g " << gerr << '\n';
        if (!(herr < 1e-8 && gerr < 1e-8)) return 1;
    }
}
