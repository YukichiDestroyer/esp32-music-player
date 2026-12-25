# step107: 本家 libopus(opus-1.5.2)から、音を戻すのに要るファイルだけを src/opus/ に写す
#   使い方: python -I tools/vendor_opus.py <opus-1.5.2 を広げたフォルダ>
#   Arduino はスケッチの src/ の下を全部コンパイルするが、-D や -I を足せない。そこで
#   ・ファイルを 1つのフォルダに平らに並べ、#include "celt/x.h" などを #include "x.h" にする
#   ・.c の頭に #include "opus_config.h"(固定小数点・デコードだけ・作業用は PSRAM の疑似スタック)を足す
#   ・stack_alloc.h の疑似スタックを、タスクごと(__thread)・呼ぶ側が場所を渡す形にする(下の STACK_*)
import os, re, sys, shutil

SRC = sys.argv[1]
HERE = os.path.dirname(os.path.abspath(__file__))
DST = os.path.join(HERE, '..', 'src', 'opus')

# デコーダーに要る .c(エンコーダー・浮動小数点・x86/ARM 用は入れない)
CELT = '''bands celt celt_decoder cwrs entcode entdec entenc kiss_fft laplace mathops mdct modes pitch
celt_lpc quant_bands rate vq'''.split()
SILK = '''CNG code_signs init_decoder decode_core decode_frame decode_parameters decode_indices decode_pulses
decoder_set_fs dec_API gain_quant interpolate LP_variable_cutoff NLSF_decode PLC shell_coder tables_gain
tables_LTP tables_NLSF_CB_NB_MB tables_NLSF_CB_WB tables_other tables_pitch_lag tables_pulses_per_block
NLSF_unpack stereo_MS_to_LR stereo_decode_pred decode_pitch bwexpander bwexpander_32 LPC_inv_pred_gain
LPC_fit table_LSF_cos pitch_est_tables resampler resampler_down2_3 resampler_down2 resampler_private_AR2
resampler_private_down_FIR resampler_private_IIR_FIR resampler_private_up2_HQ resampler_rom sigm_Q15 sort
sum_sqr_shift lin2log log2lin inner_prod_aligned biquad_alt NLSF2A NLSF_stabilize LPC_analysis_filter'''.split()
OPUS = 'opus opus_decoder extensions'.split()

HDR_DIRS = ['include', 'celt', 'silk', 'src']

STACK_OLD = '''#define ALLOC_STACK char *_saved_stack; (global_stack = (global_stack==0) ? (scratch_ptr=opus_alloc_scratch(GLOBAL_STACK_SIZE)) : global_stack); _saved_stack = global_stack;'''
STACK_NEW = '''#define ALLOC_STACK char *_saved_stack = global_stack;   /* step107: 場所は呼ぶ側が opus_esp_stack で渡す */'''
PUSH_OLD = '''#define PUSH(stack, size, type) (ALIGN((stack),sizeof(type)/(sizeof(char))),(stack)+=(size)*(sizeof(type)/(sizeof(char))),(type*)((stack)-(size)*(sizeof(type)/(sizeof(char)))))'''
PUSH_NEW = '''#define PUSH(stack, size, type) (ALIGN((stack),sizeof(type)/(sizeof(char))),(stack)+=(size)*(sizeof(type)/(sizeof(char))),(((stack)>opus_stack_peak)?(opus_stack_peak=(stack)):0),(type*)((stack)-(size)*(sizeof(type)/(sizeof(char)))))   /* step107: 一番深い所を覚える */'''
DECL_OLD = '''#ifdef CELT_C
char *scratch_ptr=0;
char *global_stack=0;
#else
extern char *global_stack;
extern char *scratch_ptr;
#endif /* CELT_C */'''
DECL_NEW = '''/* step107: タスクごと(__thread)。再生とまとめて測るが同時にデコードしてもぶつからない */
#ifdef CELT_C
__thread char *scratch_ptr=0;
__thread char *global_stack=0;
__thread char *opus_stack_peak=0;
#else
extern __thread char *global_stack;
extern __thread char *scratch_ptr;
extern __thread char *opus_stack_peak;
#endif /* CELT_C */'''

INC = re.compile(r'#\s*include\s+"([^"]+)"')


def fix_includes(text):
    return INC.sub(lambda m: '#include "%s"' % os.path.basename(m.group(1)), text)


def main():
    os.makedirs(DST, exist_ok=True)      # 自分で書いた opus_config.h・opus_esp.c は消さない
    seen = {}
    for d in HDR_DIRS:
        for f in sorted(os.listdir(os.path.join(SRC, d))):
            if not f.endswith('.h'):
                continue
            if f in seen:
                raise SystemExit('同じ名前のヘッダー: %s(%s と %s)' % (f, seen[f], d))
            seen[f] = d
            text = open(os.path.join(SRC, d, f), encoding='utf-8', errors='strict').read()
            text = fix_includes(text)
            if f == 'stack_alloc.h':
                for a, b in ((STACK_OLD, STACK_NEW), (PUSH_OLD, PUSH_NEW), (DECL_OLD, DECL_NEW)):
                    if text.count(a) != 1:
                        raise SystemExit('stack_alloc.h の書きかえる所が見つからない: ' + a[:40])
                    text = text.replace(a, b)
            open(os.path.join(DST, f), 'w', encoding='utf-8', newline='\n').write(text)
    n = 0
    for d, names in (('celt', CELT), ('silk', SILK), ('src', OPUS)):
        for name in names:
            f = name + '.c'
            text = open(os.path.join(SRC, d, f), encoding='utf-8').read()
            text = '#include "opus_config.h"   /* step107 */\n' + fix_includes(text)
            out = f if f not in seen else d + '_' + f
            if os.path.exists(os.path.join(DST, out)):
                out = d + '_' + f
            open(os.path.join(DST, out), 'w', encoding='utf-8', newline='\n').write(text)
            n += 1
    shutil.copy(os.path.join(SRC, 'COPYING'), os.path.join(DST, 'COPYING'))
    print('ヘッダー %d・ソース %d を %s に写した' % (len(seen), n, os.path.normpath(DST)))


main()
