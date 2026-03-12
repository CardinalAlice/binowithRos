//
// Created by jiange on 2026/3/12.
//

#include "coordinate_transformation.hpp"

TransformationCalculator:: TransformationCalculator():TransformedData(0,0,0,0)
{;}

TransformationCalculator:: ~TransformationCalculator()
{
    this->clear();
}

void TransformationCalculator::addData(float x, float y, float z, uint64_t t, float yaw, bool is_volleyball){

    if(is_volleyball){
        this->VolleyballdataBuffer.push_back(DataPoint(x, y, z, t));
        if (this->VolleyballdataBuffer.size() > 1) {
            this->VolleyballdataBuffer.pop_front();
        }
    }
    else{
        this->CoordinateDataBuffer.push_back(LidarPoint(x, y, z, yaw, t));
        // auto it = CoordinateDataBuffer.end();
        // it--;
        //         std::cout << it->t << std::endl;
        if (this->CoordinateDataBuffer.size() > 100) {
            this->CoordinateDataBuffer.pop_front();
        }
    }

}

//
int TransformationCalculator::calculateLatestData(float x, float y, float z, float yaw, uint64_t t) {
    if (this->VolleyballdataBuffer.empty()|| this->CoordinateDataBuffer.empty() ) {
        addData(x, y, z, yaw, t, true);
        return 1;
    }
    // 取最接近的1个点
    auto it = this->CoordinateDataBuffer.end();
    it--;
    // auto it2 = this->VolleyballdataBuffer.end();
    // it2--;
    // int i=0;
    // do
    // {
        
    //     if(it == CoordinateDataBuffer.begin()){
    //         addData(x, y, z, yaw, t, true);   
    //         std::cout << "777_" << it->t << std::endl;       
    //         return 2;
    //     }
    //     it--;
    //     i++;
    //     std::cout << "999_" << it->t << std::endl;
    // } while (it->t > t&&i<=6);
        // std::cout << "666_" << t<< std::endl;

    // float proportion = ( it->t - it2->t ) / t - it2->t;
    float jiaodu = it->yaw * M_PI/180;   

    // this->TransformedData = DataPoint(it->x + (it2->x + (x - it2->x)*proportion)*cos(jiaodu) - (it2->y + (y - it2->y)*proportion)*sin(jiaodu),
    //                                   it->y + (it2->x + (x - it2->x)*proportion)*sin(jiaodu) + (it2->y + (y - it2->y)*proportion)*cos(jiaodu),
    //                                   it2->z + (z - it2->z)*proportion,
    //                                   it->t);
        this->TransformedData = DataPoint(it->x + x * cos(jiaodu) - y * sin(jiaodu),
                                      it->y + x * sin(jiaodu) + y * cos(jiaodu),
                                      z ,
                                      t);
    addData(x, y, z, yaw, t, true);
    return 3;
}

void TransformationCalculator:: clear() {
    this->VolleyballdataBuffer.clear();
    this->CoordinateDataBuffer.clear();
    this->TransformedData = DataPoint(0,0,0,0);
}