// Per-repetition whitening, reset at each frame boundary. Phase zero is
// unmodified so the replay RAM records the original coded words. Distinct
// nonzero PRBS7 seeds make a wrong Chase-combining phase fail LDPC/CRC rather
// than accepting linear mixtures of adjacent valid codewords. No airtime cost.
function [6:0] kbnn_rep_seed;
    input [1:0] phase;
    begin
        case (phase)
        2'd1: kbnn_rep_seed=7'h01;
        2'd2: kbnn_rep_seed=7'h15;
        2'd3: kbnn_rep_seed=7'h52;
        default: kbnn_rep_seed=7'd0;
        endcase
    end
endfunction
function [70:0] kbnn_rep_word;
    input [6:0] state;
    reg [6:0] s;
    reg [63:0] mask;
    integer k;
    begin
        s=state;
        for (k=0;k<64;k=k+1) begin
            mask[k]=s[6];
            s={s[5:0],s[6]^s[5]};
        end
        kbnn_rep_word={s,mask};
    end
endfunction
