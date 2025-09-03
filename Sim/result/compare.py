import os

os.chdir(os.path.dirname(__file__))

def compare_files(file1_path, file2_path, output_file):
    with open(file1_path, 'r') as file1, open(file2_path, 'r') as file2:
        lines1 = file1.readlines()
        lines2 = file2.readlines()

    # Open the output file in write mode
    with open(output_file, 'w') as out:
        # Find and print differences
        differences_found = False
        for i, (line1, line2) in enumerate(zip(lines1, lines2), 1):
            if line1 != line2:
                differences_found = True
                print_and_write(out, f'Difference at line {i}:')
                print_and_write(out, f'{file1_path}:\t{line1.strip()}')
                print_and_write(out, f'{file2_path}:\t\t{line2.strip()}')
                print_and_write(out, '-' * 20)

        # Print line numbers from both files
        print_and_write(out, f'Total lines in {file1_path}:\t{len(lines1)}')
        print_and_write(out, f'Total lines in {file2_path}:\t\t{len(lines2)}')

        # Print a prompt based on whether differences were found
        if differences_found:
            print_and_write(out, 'Differences found.')
        else:
            print_and_write(out, 'No differences found.')

def print_and_write(file, message):
    print(message)
    file.write(message + '\n')

def main(ref_file):
    file_path = 'wme_str.txt'
    output_file = 'compare_result.txt'
    compare_files(ref_file, file_path, output_file)

if __name__ == "__main__":
    # main('ref_bw_str.txt')
    main('ref_wj_str_9Chip.txt')