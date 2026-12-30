// Strict Verilog-2001 W=8 $fgetc hexadecimal vector loader.
// Enforces exact word count, exactly 8 valid hex chars per line, LF or CRLF
// line termination, clean $ferror status, and exact EOF with no trailing data.

reg [31:0] hex_load_buf [0:4095];

task load_hex_buf;
    input [8*256-1:0] path;
    input integer     n_words;
    integer           fd;
    integer           line_idx;
    integer           col;
    integer           ch;
    integer           nib;
    integer           ferr;
    reg [31:0]        word_val;
    reg [639:0]       io_msg;
begin
    if ((n_words < 1) || (n_words > 4096)) begin
        $display("LOAD_ERR: file='%0s' invalid n_words=%0d (must be 1..4096)", path, n_words);
        $stop;
    end

    fd = $fopen(path, "rb");
    if (fd == 0) begin
        $display("LOAD_ERR: cannot open file='%0s'", path);
        $stop;
    end

    for (line_idx = 0; line_idx < n_words; line_idx = line_idx + 1) begin
        word_val = 32'd0;
        for (col = 0; col < 8; col = col + 1) begin
            ch = $fgetc(fd);
            ferr = $ferror(fd, io_msg);
            if (ferr != 0) begin
                $display("LOAD_ERR: file='%0s' line=%0d col=%0d io_error='%0s'",
                         path, line_idx + 1, col + 1, io_msg);
                $fclose(fd);
                $stop;
            end
            if (ch == -1) begin
                $display("LOAD_ERR: file='%0s' line=%0d col=%0d unexpected EOF (expected %0d lines)",
                         path, line_idx + 1, col + 1, n_words);
                $fclose(fd);
                $stop;
            end
            if ((ch == 10) || (ch == 13)) begin
                if (col == 0) begin
                    $display("LOAD_ERR: file='%0s' line=%0d col=1 empty line",
                             path, line_idx + 1);
                end else begin
                    $display("LOAD_ERR: file='%0s' line=%0d col=%0d short line (got %0d hex chars)",
                             path, line_idx + 1, col + 1, col);
                end
                $fclose(fd);
                $stop;
            end

            if ((ch >= 48) && (ch <= 57)) begin
                nib = ch - 48;
            end else if ((ch >= 65) && (ch <= 70)) begin
                nib = ch - 65 + 10;
            end else if ((ch >= 97) && (ch <= 102)) begin
                nib = ch - 97 + 10;
            end else begin
                $display("LOAD_ERR: file='%0s' line=%0d col=%0d illegal hex char 0x%02x",
                         path, line_idx + 1, col + 1, ch);
                $fclose(fd);
                $stop;
            end

            word_val = {word_val[27:0], nib[3:0]};
        end

        // Expect LF (10) or CRLF (13 followed by 10)
        ch = $fgetc(fd);
        ferr = $ferror(fd, io_msg);
        if (ferr != 0) begin
            $display("LOAD_ERR: file='%0s' line=%0d col=9 io_error='%0s'",
                     path, line_idx + 1, io_msg);
            $fclose(fd);
            $stop;
        end
        if (ch == -1) begin
            $display("LOAD_ERR: file='%0s' line=%0d col=9 missing newline at EOF",
                     path, line_idx + 1);
            $fclose(fd);
            $stop;
        end else if (ch == 13) begin
            ch = $fgetc(fd);
            ferr = $ferror(fd, io_msg);
            if (ferr != 0) begin
                $display("LOAD_ERR: file='%0s' line=%0d col=10 io_error='%0s'",
                         path, line_idx + 1, io_msg);
                $fclose(fd);
                $stop;
            end
            if (ch != 10) begin
                $display("LOAD_ERR: file='%0s' line=%0d col=10 bare CR without LF (char 0x%02x)",
                         path, line_idx + 1, ch);
                $fclose(fd);
                $stop;
            end
        end else if (ch != 10) begin
            $display("LOAD_ERR: file='%0s' line=%0d col=9 line too long (unexpected char 0x%02x)",
                     path, line_idx + 1, ch);
            $fclose(fd);
            $stop;
        end

        hex_load_buf[line_idx] = word_val;
    end

    // Verify exact EOF with no trailing lines or garbage
    ch = $fgetc(fd);
    ferr = $ferror(fd, io_msg);
    if (ferr != 0) begin
        $display("LOAD_ERR: file='%0s' line=%0d col=1 io_error='%0s'",
                 path, n_words + 1, io_msg);
        $fclose(fd);
        $stop;
    end
    if (ch != -1) begin
        $display("LOAD_ERR: file='%0s' line=%0d col=1 trailing data after %0d expected lines (char 0x%02x)",
                 path, n_words + 1, n_words, ch);
        $fclose(fd);
        $stop;
    end

    $fclose(fd);
end
endtask
