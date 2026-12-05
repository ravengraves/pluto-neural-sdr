#ifndef KBNN_RELIABILITY_H
#define KBNN_RELIABILITY_H
#include <stddef.h>
#include <stdint.h>
struct kbnn_reliability {
    double mean[7],std[7],hidden[8][7],bias[8],output[8],offset;
};
int kbnn_reliability_load(struct kbnn_reliability *,const char *,char *,size_t);
unsigned kbnn_reliability_predict(const struct kbnn_reliability *,double,double,uint32_t,unsigned,unsigned);
#endif
