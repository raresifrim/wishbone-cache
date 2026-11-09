package util_pkg;

    parameter int BRAM72 = 72;
    parameter int BRAM36 = 36;
    parameter int BRAM18 = 18;
    parameter int BRAM9 = 9;

    parameter int BRAM72_DEPTH = 512;
    parameter int BRAM36_DEPTH = 1024;
    parameter int BRAM18_DEPTH = 2048;
    parameter int BRAM9_DEPTH = 4096;

    typedef struct{
        int b72;
        int b36;
        int b18;
        int b9;
        int total;
    } ram_config_t;

    function automatic ram_config_t getTagBankConfig(input int tag_width, input int cache_ways);
        
        //optimal by brute force search, but could be improved with a more intelligent algorithm
        //also only optimal for tag widths, but not by depth, so could be improved to be optimal for both width and depth

        int b72=0, b36=0, b18=0, b9=0, total=0;
        int n = cache_ways;

        //54-bit is already a more than sufficient tag width for a 64-bit address space, no need to support larger tag widths
        if (tag_width > BRAM36 + BRAM18)
            $error("TAG_WIDTH %0d exceeds supported maximum %0d", tag_width, BRAM36 + BRAM18);

        if (cache_ways <= 0)
            $error("CACHE_WAYS %0d is not a valid number of cache ways", cache_ways);

       if (tag_width <= BRAM9) begin 
            b9  = n; 
        end else if (tag_width <= BRAM18) begin 
            b18 = n;
        end else if (tag_width <= BRAM18 + BRAM9) begin 
            b18 = n;
            b9  = n; 
        end else if (tag_width <= BRAM36) begin 
            b36 = n;
        end else if (tag_width <= BRAM36 + BRAM9) begin 
            b36 = n;
            b9  = n;
        end else begin // up to 54 bits
            b36 = n; 
            b18 = n; 
        end 
        
        total = b72 + b36 + b18 + b9;
        return ram_config_t'{b72, b36, b18, b9, total};

    endfunction

    function automatic ram_config_t getDataBankConfig(input int data_width, input int line_size);
        
        int b72=0, b36=0, b18=0, b9=0, total=0;
        int num_words = (line_size * 8) / data_width;
        
        if (data_width > BRAM72) 
            $error("Data width %0d exceeds maximum supported width of %0d", data_width, BRAM72);

        if(line_size < data_width/8)
            $error("Line size %0d is too small for data width %0d", line_size, data_width);
        
        if (data_width > BRAM36) begin //usually one jumps from 32-bits to 64-bits, so this is the most common case
            b72 = num_words;
        end else if (data_width > BRAM18) begin
            b36 = num_words;
        end else if (data_width > BRAM9) begin
            b18 = num_words;
        end else begin
            b9 = num_words;
        end
        
        total = b72 + b36 + b18 + b9;
        return ram_config_t'{b72, b36, b18, b9, total};

    endfunction

endpackage : util_pkg
