/* Small, bounded JSON reader for the frozen global_wscale_bler model schema. */
#include "kbnn_reliability.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
struct token { size_t a,b; int end,kind; };
struct json { char text[65537]; size_t pos,size; struct token t[2048]; int count; };
static void space(struct json *j) { while(j->pos<j->size && isspace((unsigned char)j->text[j->pos]))j->pos++; }
static int parse(struct json *j,int depth) {
    space(j); if(depth>32 || j->count>=2048 || j->pos>=j->size)return -1;
    int i=j->count++; struct token *t=&j->t[i]; t->a=j->pos;
    char c=j->text[j->pos++];t->kind=c;
    if(c=='{' || c=='[') {
        space(j);char close=c=='{'?'}':']';
        if(j->pos<j->size && j->text[j->pos]==close)j->pos++;
        else for(;;) {
            if(c=='{') { space(j);if(j->pos>=j->size || j->text[j->pos]!='"' || parse(j,depth+1)<0)return -1;
                space(j);if(j->pos>=j->size || j->text[j->pos++]!=':')return -1; }
            if(parse(j,depth+1)<0)return -1;
            space(j);if(j->pos>=j->size)return -1;
            char d=j->text[j->pos++];if(d==close)break;if(d!=',')return -1;
        }
    } else if(c=='"') {
        int closed=0;
        while(j->pos<j->size) {
            unsigned char d=(unsigned char)j->text[j->pos++];
            if(d=='"'){closed=1;break;}
            if(d<32)return -1;
            if(d=='\\') { if(j->pos>=j->size)return -1;char e=j->text[j->pos++];
                if(e=='u'){for(int k=0;k<4;k++)if(j->pos>=j->size || !isxdigit((unsigned char)j->text[j->pos++]))return -1;}
                else if(!strchr("\"\\/bfnrt",e))return -1; }
        }
        if(!closed)return -1;
    } else {
        while(j->pos<j->size && !strchr(",]} \t\r\n",j->text[j->pos]))j->pos++;
        if(c=='t' || c=='f' || c=='n') {
            const char *v=c=='t'?"true":c=='f'?"false":"null";
            if(j->pos-t->a!=strlen(v) || strncmp(j->text+t->a,v,strlen(v)))return -1;
        } else {
            char *end;double v=strtod(j->text+t->a,&end);
            if(!isfinite(v) || end!=j->text+j->pos)return -1;
            t->kind='#';
        }
    }
    t->b=j->pos;t->end=j->count;return i;
}
static int same(struct json *j,int i,const char *s) {
    return i>=0 && j->t[i].kind=='"' && j->t[i].b-j->t[i].a==strlen(s)+2 && !strncmp(j->text+j->t[i].a+1,s,strlen(s));
}
static int field(struct json *j,int object,const char *name) {
    if(object<0 || j->t[object].kind!='{')return -1;
    int found=-1;
    for(int i=object+1;i<j->t[object].end;) {
        int value=i+1;if(same(j,i,name)){if(found>=0)return -1;found=value;}
        i=j->t[value].end;
    }
    return found;
}
static int array(struct json *j,int i,double *out,int count) {
    if(i<0 || j->t[i].kind!='[')return -1;
    int n=0;
    for(int k=i+1;k<j->t[i].end;k++) {
        if(j->t[k].kind=='[')continue;
        if(j->t[k].kind!='#' || n>=count)return -1;
        out[n++]=strtod(j->text+j->t[k].a,NULL);
    }
    return n==count?0:-1;
}
static int scalar(struct json *j,int i,double *out) {
    if(i<0 || j->t[i].kind!='#')return -1;
    *out=strtod(j->text+j->t[i].a,NULL);return 0;
}
int kbnn_reliability_load(struct kbnn_reliability *m,const char *path,char *error,size_t capacity) {
    struct json *j=calloc(1,sizeof(*j));int ok=0;FILE *f=fopen(path,"rb");
    if(!j || !f){snprintf(error,capacity,"cannot open model");if(f)fclose(f);free(j);return -1;}
    j->size=fread(j->text,1,65536,f);int extra=fgetc(f),bad=ferror(f);fclose(f);
    if(extra!=EOF || bad || parse(j,0)!=0)goto done;
    space(j);if(j->pos!=j->size || !same(j,field(j,0,"model_kind"),"global_wscale_bler"))goto done;
    double schema;if(scalar(j,field(j,0,"schema_version"),&schema) || schema!=1)goto done;
    const char *names[]={"log2_noise_plus1","log2_signal_plus1","log2_sigma2_plus1","log2_nominal_wscale_plus1","mod0","mod1","mod2"};
    int features=field(j,0,"feature_names");if(features<0 || j->t[features].kind!='[')goto done;
    int at=features+1;for(int k=0;k<7;k++){if(at>=j->t[features].end || !same(j,at,names[k]))goto done;at=j->t[at].end;}
    if(at!=j->t[features].end)goto done;
    double hidden[56];
    if(array(j,field(j,0,"mean"),m->mean,7) || array(j,field(j,0,"std"),m->std,7) ||
       array(j,field(j,0,"hidden_weight"),hidden,56) || array(j,field(j,0,"hidden_bias"),m->bias,8) ||
       array(j,field(j,0,"output_weight"),m->output,8) || array(j,field(j,0,"output_bias"),&m->offset,1))goto done;
    memcpy(m->hidden,hidden,sizeof(hidden));
    for(int k=0;k<7;k++)if(m->std[k]<=0)goto done;
    int decoder=field(j,0,"decoder");double e,it;
    if(scalar(j,field(j,decoder,"e_blocks"),&e) || e!=20 || scalar(j,field(j,decoder,"iterations"),&it) || it!=6)goto done;
    ok=1;
done:
    if(!ok)snprintf(error,capacity,"invalid/incompatible global_wscale_bler model schema");
    free(j);return ok?0:-1;
}
unsigned kbnn_reliability_predict(const struct kbnn_reliability *m,double noise,double signal,uint32_t sigma,unsigned nominal,unsigned mod) {
    double x[7]={log2(1+fmax(0,noise)),log2(1+fmax(0,signal)),log2(1+(double)sigma),log2(1+(nominal&65535)),mod==0,mod==1,mod==2};
    for(int k=0;k<7;k++)x[k]=(x[k]-m->mean[k])/m->std[k];
    double adjustment=m->offset;
    for(int h=0;h<8;h++){double a=m->bias[h];for(int k=0;k<7;k++)a+=x[k]*m->hidden[h][k];adjustment+=m->output[h]*tanh(a);}
    adjustment=fmax(-log(8.),fmin(adjustment,log(4.)));
    double w=floor((nominal&65535)*exp(adjustment)+.5);
    return (unsigned)fmax(1,fmin(w,65535));
}
