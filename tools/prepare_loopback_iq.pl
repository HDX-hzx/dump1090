#!/usr/bin/env perl
use strict;
use warnings;

sub positive_integer {
    my ($name, $value) = @_;
    die "$name must be a positive integer\n"
        unless defined($value) && $value =~ /^[1-9][0-9]*$/;
    return int($value);
}

@ARGV == 2 || @ARGV == 4
    or die "usage: $0 INPUT OUTPUT [INTERPOLATION REPEAT]\n";
my ($input, $output, $interpolation, $repeat) = @ARGV;
$interpolation = positive_integer("INTERPOLATION",
    defined($interpolation) ? $interpolation : 2);
$repeat = positive_integer("REPEAT", defined($repeat) ? $repeat : 100);

open my $in, "<:raw", $input or die "open $input: $!\n";
local $/;
my $data = <$in>;
close $in or die "close $input: $!\n";
die "$input is empty\n" unless defined($data) && length($data) > 0;
die "$input has an odd byte count\n" if length($data) % 2;

my $interpolated = "";
for (my $offset = 0; $offset < length($data); $offset += 2) {
    my $sample = substr($data, $offset, 2);
    $interpolated .= $sample x $interpolation;
}

open my $out, ">:raw", $output or die "open $output: $!\n";
for (1 .. $repeat) {
    print {$out} $interpolated or die "write $output: $!\n";
}
close $out or die "close $output: $!\n";

my $input_samples = length($data) / 2;
my $output_samples = $input_samples * $interpolation * $repeat;
print "Prepared $output: input-samples=$input_samples ",
    "interpolation=$interpolation repeat=$repeat ",
    "output-samples=$output_samples\n";
