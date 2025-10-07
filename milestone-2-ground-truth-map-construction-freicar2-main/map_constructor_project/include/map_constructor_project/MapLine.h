//
// Created by freicar on 11/26/24.
//
#include "MapPoint.h"

#ifndef MAP_CONSTRUCTOR_PROJECT_MAPLINE_H
#define MAP_CONSTRUCTOR_PROJECT_MAPLINE_H


class MapLine {
public:
    MapLine(MapPoint p1, MapPoint p2)
            : point1(p1), point2(p2) {};
    MapPoint point1;
    MapPoint point2;
};


#endif //MAP_CONSTRUCTOR_PROJECT_MAPLINE_H
