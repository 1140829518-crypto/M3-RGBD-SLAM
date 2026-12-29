#pragma once
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <atomic>
namespace Stage4 {
struct Counts {std::atomic<unsigned long long> n[8][2]{};~Counts(){FILE*f=std::fopen("path_counts.csv","wx");if(f){const char*names[]={"MapPointTemporal","FrameTemporal","SetDynamicBelief","MergeDynamicBeliefFrom","ObjectAdapter","SemanticObjectMap","ObjectCenters","ObjectBelief"};for(int i=0;i<8;++i)for(int j=0;j<2;++j)std::fprintf(f,"%s,%d,%llu\n",names[i],j,n[i][j].load());std::fclose(f);}}};
inline bool gate(const char* key,const char* site){const char*v=std::getenv(key);bool on=!v||std::strcmp(v,"0");static Counts c;int i=!std::strcmp(site,"MapPointTemporal")?0:!std::strcmp(site,"FrameTemporal")?1:!std::strcmp(site,"SetDynamicBelief")?2:!std::strcmp(site,"MergeDynamicBeliefFrom")?3:!std::strcmp(site,"ObjectAdapter")?4:!std::strcmp(site,"SemanticObjectMap")?5:!std::strcmp(site,"ObjectCenters")?6:7;++c.n[i][int(on)];return on;}
}
