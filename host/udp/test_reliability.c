#include "kbnn_reliability.h"
#include <stdio.h>
int main(int argc,char **argv) {
    struct kbnn_reliability m;char error[200];
    if(argc!=2)return 2;
    if(kbnn_reliability_load(&m,argv[1],error,sizeof(error))){fprintf(stderr,"%s\n",error);return 1;}
    double noise,signal;unsigned sigma,nominal,mod;
    while(scanf("%lf %lf %u %u %u",&noise,&signal,&sigma,&nominal,&mod)==5)
        printf("%u\n",kbnn_reliability_predict(&m,noise,signal,sigma,nominal,mod));
    return 0;
}
