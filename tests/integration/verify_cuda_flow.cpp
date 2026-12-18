// Standalone test against the same object as vins_node. No ROS or vehicle.
#include "cuda_flow.hpp"
#include <opencv2/imgproc.hpp>
#include <iostream>

int main() {
    ualCudaInit();
    cv::setNumThreads(2);
    cv::RNG rng(99);
    for (auto size : {cv::Size(640,360), cv::Size(1280,720)}) {
        cv::Mat a(size,CV_8U), b;
        rng.fill(a,cv::RNG::UNIFORM,0,256);
        cv::GaussianBlur(a,a,{5,5},1);
        const cv::Point2f delta(4,-3);
        cv::warpAffine(a,b,cv::Matx23f(1,0,delta.x,0,1,delta.y),size);
        std::vector<cv::Point2f> pts, next;
        for(int y=60;y<size.height-60;y+=24)
            for(int x=60;x<size.width-60;x+=40)
                pts.emplace_back(x,y);
        std::vector<uchar> ok;
        for (int mode : {0,1,2}) {
            auto seed = pts;
            for (auto& p:seed) p += mode==1 ? delta : cv::Point2f(-3000,-3000);
            ualCudaTrack(a,b,pts,next,ok,mode ? &seed : nullptr,true);
            CV_Assert(ok.size()==pts.size() && next.size()==pts.size());
            int correct = 0;
            for(size_t i=0;i<pts.size();++i)
                if(ok[i] && cv::norm(next[i]-pts[i]-delta)<0.25) ++correct;
            std::cout<<size<<" mode="<<mode<<" within 0.25 px: "<<correct<<"/"<<pts.size()<<std::endl;
            if(correct < 0.90*pts.size()) return 1;
        }
    }
}
