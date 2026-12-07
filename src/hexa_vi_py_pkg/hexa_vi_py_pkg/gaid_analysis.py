import pandas as pd
import numpy as np
import math
import matplotlib.pyplot as plt
from scipy.signal import find_peaks, detrend
from reportlab.lib.pagesizes import letter, landscape
from reportlab.platypus import SimpleDocTemplate, Table, TableStyle, Paragraph, Spacer, PageBreak, Image
from reportlab.lib import colors
from reportlab.lib.styles import getSampleStyleSheet
import os
import glob
from datetime import datetime
import traceback
from matplotlib.ticker import MaxNLocator

# Import libraries for correct Persian rendering, with a fallback
try:
    import arabic_reshaper
    from bidi.algorithm import get_display
    persian_support = True
    print("Persian libraries found. Titles will be rendered correctly.")
except ImportError:
    persian_support = False
    print("Warning: Persian libraries not found. Titles will be in English.")

import rclpy
from rclpy.node import Node
from hexa_vi_interfaces.msg import Report
import shutil
import sys
import traceback

# Your entire existing code here (the functions and logic you've written)
# For brevity, I'll place them inside the class and reorganize as methods

class ReportGeneratorNode(Node):
    def __init__(self):
        super().__init__('report_generator_node')

        self.subscription = self.create_subscription(Report, 'Report', self.patient_callback,10)
        # self.timer_1 = self.create_timer(0.003, self.patient_callback)

        self.patient_id = None
        self.patient_name = None
        self.leg_length = None
        self.right_coef = None
        self.left_coef = None
        
        print("Report Generator Node initialized and waiting for patient data...")
        

    def patient_callback(self, msg):
        self.patient_id = msg.patient_id
        self.patient_name = msg.patient_name
        self.leg_length = msg.leg_length  
        self.right_coef = msg.right_coef
        self.left_coef = msg.left_coef      
        
        print(f"Received data: ID={self.patient_id}, Name={self.patient_name}, Leg Length={self.leg_length}m, Right_coe={self.right_coef}, Left_coef={self.left_coef}")

        # Construct folder path based on patient_id (you can adjust this logic)
        folder_path = f"records/{self.patient_id}_{self.patient_name}"
        output_pdf = f"records/{self.patient_id}_{self.patient_name}/{self.patient_id}_{self.patient_name}_report.pdf"
        print(folder_path)
        

        if not os.path.isdir(folder_path):
            print(f"Data folder '{folder_path}' does not exist.")
            return

        try:
            csv_files = sorted(glob.glob(os.path.join(folder_path, '*.csv')))
            if not csv_files:
                print(f"No CSV files found in folder '{folder_path}'")
                return
            else:
                session_data = []
                for file in csv_files:
                        summary, filename, session_dt = self.analyze_single_session(file, self.leg_length)
                        if summary is not None:
                            session_data.append((summary, filename, session_dt))

                if session_data:
                        self.generate_trend_report(session_data, folder_path, output_pdf)
                else:
                    self.destroy_node()
                    rclpy.shutdown()
                    sys.exit(1)
                    print("\nAnalysis failed for all sessions. No report generated.")
        except ValueError:
            traceback.print_exc()
            print("\nError: Invalid input. Please enter a valid number for leg length.")
            self.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        except Exception as e:
            print(f"\nAn unexpected error occurred: {e}")
            self.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
            traceback.print_exc()

    def read_gait_data_from_csv(self, filename: str):
        try:
            df = pd.read_csv(filename)

            if df.empty:
                raise ValueError("CSV file is empty.")

            df.replace(r'^\s*$', np.nan, regex=True, inplace=True)
            df.dropna(inplace=True)

            required_columns = ['SMCmr_pos', 'SMCml_pos']
            if not all(col in df.columns for col in required_columns):
                raise ValueError(f"CSV file must contain columns: {', '.join(required_columns)}")

            sampling_rate = 200.0
            if 'callback_time' in df.columns and len(df['callback_time']) > 1 and np.mean(np.diff(df['callback_time'])) > 1e-6:
                calculated_rate = 1 / np.mean(np.diff(df['callback_time']))
                if 10 < calculated_rate < 1000:
                    sampling_rate = calculated_rate

            df['callback_time'] = np.arange(len(df)) / sampling_rate
            return df, sampling_rate

        except Exception as e:
            print(f"Could not read/process {os.path.basename(filename)}. Error: {e}")
            return None, None

    def adaptive_peak_detection(self, angles: np.ndarray, sampling_rate: float):
        """Detects gait events using an adaptive method with a minimum prominence."""
        signal_range = np.ptp(angles)
        min_prominence_deg = 5.0
        prominence = max(min_prominence_deg, signal_range * 0.15)
        min_dist_seconds = 0.5
        distance = int(min_dist_seconds * sampling_rate)
        max_indices, _ = find_peaks(angles, prominence=prominence, distance=distance)
        min_indices, _ = find_peaks(-angles, prominence=prominence, distance=distance)
        return np.sort(max_indices), np.sort(min_indices)
    
    def analyze_single_session(self, csv_path: str, leg_length: float):
        """Analyzes a single session using the robust scipy-based method."""
        print(f"Analyzing session: {os.path.basename(csv_path)}...")
        df, sampling_rate = self.read_gait_data_from_csv(csv_path)
        if df is None: return None, None, None
        time = df['callback_time'].values
        right_pos_raw, left_pos_raw = df['SMCmr_pos'].values, -df['SMCml_pos'].values

        right_pos_detrended, left_pos_detrended = detrend(right_pos_raw), detrend(left_pos_raw)
        
        right_max_idx, right_min_idx = self.adaptive_peak_detection(right_pos_detrended, sampling_rate)
        left_max_idx, left_min_idx = self.adaptive_peak_detection(left_pos_detrended, sampling_rate)
        
        results_data = []
        
        # Process Right Leg
        for i in range(len(right_min_idx) - 1):
            start_idx = right_min_idx[i]
            end_idx = right_min_idx[i+1]
            peaks_in_stride = right_max_idx[(right_max_idx > start_idx) & (right_max_idx < end_idx)]
            
            if len(peaks_in_stride) == 1:
                peak_idx = peaks_in_stride[0]
                stride_time = time[end_idx] - time[start_idx]
                stance_time = time[end_idx] - time[peak_idx]
                swing_time = time[peak_idx] - time[start_idx]
                cadence = (60 / stride_time) * 2
                theta_r_deg = right_pos_raw[peak_idx]
                # print('right')
                # print(right_pos_raw[peak_idx])
                theta_l_deg = left_pos_raw[peak_idx]
                # print(left_pos_raw[peak_idx])
                angle_diff_rad = math.radians(theta_r_deg - theta_l_deg)
                L_sq = leg_length * leg_length
                if(self.right_coef): step_length = math.sqrt(2 * L_sq - 2 * L_sq * math.cos(angle_diff_rad)) - 0.4 * self.leg_length
                else: step_length = math.sqrt(2 * L_sq - 2 * L_sq * math.cos(angle_diff_rad))
                
                results_data.append({
                    'Leg': 'Right', 
                    'ROM': np.ptp(right_pos_raw[start_idx:end_idx]),
                    'Stride Time (s)': stride_time,
                    'Swing Time (s)': swing_time,
                    'Stance Time (s)': stance_time,
                    'Cadence (steps/min)': cadence,
                    'Step Length (m)': step_length,
                })

        # Process Left Leg
        for i in range(len(left_min_idx) - 1):
            start_idx = left_min_idx[i]
            end_idx = left_min_idx[i+1]
            peaks_in_stride = left_max_idx[(left_max_idx > start_idx) & (left_max_idx < end_idx)]
            
            if len(peaks_in_stride) == 1:
                peak_idx = peaks_in_stride[0]
                stride_time = time[end_idx] - time[start_idx]
                stance_time = time[end_idx] - time[peak_idx]
                swing_time = time[peak_idx] - time[start_idx]
                cadence = (60 / stride_time) * 2
                theta_r_deg = right_pos_raw[peak_idx]
                theta_l_deg = left_pos_raw[peak_idx]
                angle_diff_rad = math.radians(theta_l_deg - theta_r_deg)
                L_sq = leg_length * leg_length
                if(self.left_coef): step_length = math.sqrt(2 * L_sq - 2 * L_sq * math.cos(angle_diff_rad))  - 0.4 * self.leg_length
                else: step_length = math.sqrt(2 * L_sq - 2 * L_sq * math.cos(angle_diff_rad))
                
                results_data.append({
                    'Leg': 'Left', 
                    'ROM': np.ptp(left_pos_raw[start_idx:end_idx]),
                    'Stride Time (s)': stride_time,
                    'Swing Time (s)': swing_time,
                    'Stance Time (s)': stance_time,
                    'Cadence (steps/min)': cadence,
                    'Step Length (m)': step_length,
                })

        if not results_data:
            print(f"Warning: No valid steps detected for {os.path.basename(csv_path)}. Skipping.")
            return None, None, None
        
        results_df = pd.DataFrame(results_data)
        summary = results_df.groupby('Leg').mean()

        if 'Right' in summary.index and 'Left' in summary.index:
            summary['Cadence'] = results_df['Cadence (steps/min)'].mean() 
            avg_rom_r, avg_rom_l = summary.loc['Right', 'ROM'], summary.loc['Left', 'ROM']
            summary['Symmetry'] = (1 - abs(avg_rom_r - avg_rom_l) / (0.5 * (avg_rom_r + avg_rom_l))) * 100
            
            # ========== MODIFIED SECTION: START ==========
            try:
                filename_stem = os.path.splitext(os.path.basename(csv_path))[0]
                datetime_string = filename_stem[-19:]
                
                # Replace URL-encoded colon (%3A) with a real colon (:)
                datetime_string_cleaned = datetime_string.replace('%3A', ':')
                
                # Define the format to match "YYYY-MM-DD HH:MM:SS"
                datetime_format = '%Y-%m-%d %H:%M:%S'
                
                session_datetime = datetime.strptime(datetime_string_cleaned, datetime_format)
                
            except ValueError:
                print(f"Warning: Could not parse date from '{os.path.basename(csv_path)}'. Falling back to file modification time.")
                session_datetime = datetime.fromtimestamp(os.path.getmtime(csv_path))
            # ========== MODIFIED SECTION: END ==========
            
            return summary.reset_index(), os.path.basename(csv_path), session_datetime

        return None, None, None

    def create_persian_text_image(self, text: str, filename: str, fontsize=24, bold=True, figsize=(12, 2.0)):
        """Creates a temporary image file for a Persian title using Matplotlib."""
        if not persian_support: return None
        fig, ax = plt.subplots(figsize=figsize, dpi=500)
        fontweight = 'bold' if bold else 'normal'
        
        if " - " in text:
            parts = text.split(" - ", 1)
            english_part = parts[0] + " - "
            persian_part = parts[1]
            reshaped_persian = arabic_reshaper.reshape(persian_part)
            bidi_persian = get_display(reshaped_persian)
            final_text = english_part + bidi_persian
        else: 
            reshaped_text = arabic_reshaper.reshape(text)
            final_text = get_display(reshaped_text)

        ax.text(0.5, 0.5, final_text, ha='center', va='center', fontsize=fontsize, fontweight=fontweight)
        ax.axis('off')
        fig.savefig(filename, bbox_inches='tight', transparent=True)
        plt.close(fig)
        return filename

    def generate_trend_report(self, session_data: list, folder_path: str, output_pdf_name: str):
        """Generates the final PDF report with two individually sized images in a row."""
        doc = SimpleDocTemplate(output_pdf_name, pagesize=letter,
                                leftMargin=36, rightMargin=36, topMargin=36, bottomMargin=36)
        elements = []

        elements.append(Spacer(1, 50))
        plot_files_to_delete = []
        patient_name = os.path.basename(os.path.normpath(folder_path))

        def draw_header_footer(canvas, doc):
            canvas.saveState()
            canvas.setFont('Helvetica', 9)
            header_y = doc.pagesize[1] - doc.topMargin + 15
            canvas.drawString(doc.leftMargin, header_y, f"Patient ID and Name: {patient_name}")
            page_num_text = f"Page {canvas.getPageNumber()}"
            canvas.setFont('Helvetica', 9)
            footer_x = doc.pagesize[0] / 2
            footer_y = doc.bottomMargin - 15
            canvas.drawCentredString(footer_x, footer_y, page_num_text)
            canvas.setStrokeColorRGB(0, 0, 0)
            canvas.setLineWidth(1)
            canvas.rect(doc.leftMargin, doc.bottomMargin, doc.width, doc.height)
            canvas.restoreState()

        # --- Page 1: Header and Boxed Summary Table ---
        clinic_header_text = "Hexa Gait Analysis"
        clinic_header_img = self.create_persian_text_image(clinic_header_text, "temp_clinic_header.png", fontsize=24, bold=True, figsize=(15, 0.5))
        if clinic_header_img: elements.append(Image(clinic_header_img, width=500, height=40)); plot_files_to_delete.append(clinic_header_img)
        report_title_text = "Patient Progress Report - گزارش روند بهبود بیمار"
        report_title_img = self.create_persian_text_image(report_title_text, "temp_main_title.png", fontsize=20, bold=True, figsize=(15, 0.5))
        if report_title_img: elements.append(Image(report_title_img, width=400, height=30)); plot_files_to_delete.append(report_title_img)
        
        left_image_path = 'assets/robot.png'
        right_image_path = 'assets/lab-logo.png'
        
        left_image_size = {'width': 200, 'height': 180}
        right_image_size = {'width': 250, 'height': 100}

        image_row = []
        if os.path.exists(left_image_path):
            image_row.append(Image(left_image_path, **left_image_size))
        else:
            print(f"Warning: Image not found at '{left_image_path}'.")
            image_row.append(Spacer(left_image_size['width'], left_image_size['height']))

        if os.path.exists(right_image_path):
            image_row.append(Image(right_image_path, **right_image_size))
        else:
            print(f"Warning: Image not found at '{right_image_path}'.")
            image_row.append(Spacer(right_image_size['width'], right_image_size['height']))
            
        image_table = Table([image_row], 
                            colWidths=[left_image_size['width'], right_image_size['width']],
                            hAlign='CENTER')
        image_table.setStyle(TableStyle([('VALIGN', (0, 0), (-1, -1), 'MIDDLE')]))
        
        elements.append(Spacer(1, 12))
        elements.append(image_table)
        
        elements.append(Spacer(1, 12))
        elements.append(Paragraph(f"<b>Patient ID and Name:</b> {patient_name}", getSampleStyleSheet()['h2']))
        elements.append(Spacer(1, 12))

        if session_data:
            table_headers = ['Session', 'Date\nTime', 'Leg', 'ROM\n(deg)', 
                            'Stride\nTime\n(s)', 'Swing\nTime\n(s)', 'Stance\nTime\n(s)',
                            'Cadence\n(step/min)', 'Step\nLength\n(m)', 'Symmetry\n(%)']
            table_data = [table_headers]
            header_color = colors.HexColor("#003366")
            
            style_commands = [
                ('BACKGROUND', (0, 0), (-1, 0), header_color), ('TEXTCOLOR', (0, 0), (-1, 0), colors.whitesmoke),
                ('ALIGN', (0, 0), (-1, -1), 'CENTER'), ('VALIGN', (0, 0), (-1, -1), 'MIDDLE'),
                ('FONTNAME', (0, 0), (-1, 0), 'Helvetica-Bold'), ('GRID', (0, 0), (-1, -1), 0.5, colors.black), 
                ('FONTSIZE', (0, 0), (-1, -1), 10), 
            ]

            for i, (summary_df, filename, dt) in enumerate(session_data):
                start_row = 1 + i * 2
                left_data = summary_df[summary_df['Leg'] == 'Left'].iloc[0]
                right_data = summary_df[summary_df['Leg'] == 'Right'].iloc[0]
                
                session_text = f"Session\n#{i+1}"
                date_str = dt.strftime("%Y-%m-%d")
                time_str = dt.strftime("%H:%M")
                datetime_str = f"date:\n{date_str}\nTime:\n{time_str}"
                
                l_rom, r_rom = f"{left_data['ROM']:.1f}", f"{right_data['ROM']:.1f}"
                l_stride, r_stride = f"{left_data['Stride Time (s)']:.2f}", f"{right_data['Stride Time (s)']:.2f}"
                l_swing, r_swing = f"{left_data['Swing Time (s)']:.2f}", f"{right_data['Swing Time (s)']:.2f}"
                l_stance, r_stance = f"{left_data['Stance Time (s)']:.2f}", f"{right_data['Stance Time (s)']:.2f}"
                l_sl, r_sl = f"{left_data['Step Length (m)']:.2f}", f"{right_data['Step Length (m)']:.2f}"
                cadence, symmetry = f"{left_data['Cadence']:.1f}", f"{left_data['Symmetry']:.1f}"

                table_data.append([session_text, datetime_str, 'Left', l_rom, l_stride, l_swing, l_stance, cadence, l_sl, symmetry])
                table_data.append(['', '', 'Right', r_rom, r_stride, r_swing, r_stance, '', r_sl, ''])
                
                style_commands.extend([
                    ('SPAN', (0, start_row), (0, start_row + 1)), ('SPAN', (1, start_row), (1, start_row + 1)), 
                    ('SPAN', (7, start_row), (7, start_row + 1)), ('SPAN', (9, start_row), (9, start_row + 1)), 
                    ('BOX', (0, start_row), (-1, start_row + 1), 1.5, colors.black)
                ])
                
            col_widths = [55, 65, 35, 45, 50, 50, 50, 55, 55, 55]
            summary_table = Table(table_data, colWidths=col_widths)
            summary_table.setStyle(TableStyle(style_commands))
            elements.append(summary_table)

        # --- Page 2 and onwards: Trend Plots ---
        if session_data:
            elements.append(PageBreak())
            all_summaries = [item[0] for item in session_data]
            full_trend_df = pd.concat(all_summaries)
            if 'Leg' in full_trend_df.columns:
                full_trend_df['Session'] = np.repeat(np.arange(1, len(session_data) + 1), 2)

            param_map_persian = {
                'ROM': 'دامنه حرکتی', 'Cadence': 'سرعت گام‌برداری',
                'Step Length (m)': 'طول گام', 'Symmetry': 'تقارن حرکتی',
                'Stride Time (s)': 'زمان استراید', 'Swing Time (s)': 'زمان آونگ',
                'Stance Time (s)': 'زمان ایستایی'
            }
            parameters_to_plot = [
                'ROM', 'Cadence', 'Step Length (m)', 'Symmetry',
                'Stride Time (s)', 'Swing Time (s)', 'Stance Time (s)'
            ]
            param_titles_with_units = {
                'ROM': 'ROM (deg)', 'Cadence': 'Cadence (step/min)',
                'Step Length (m)': 'Step Length (m)', 'Symmetry': 'Symmetry (%)',
                'Stride Time (s)': 'Stride Time (s)', 'Swing Time (s)': 'Swing Time (s)',
                'Stance Time (s)': 'Stance Time (s)'
            }
            
            colors_plot = {'Right': '#0055A4', 'Left': '#4CAF50', 'Overall': '#FFC107'}
            
            for i, param in enumerate(parameters_to_plot):
                safe_param_name = param.replace(' ', '_').replace('(', '').replace(')', '').replace('/', '').replace('%', '')
                
                english_title = param_titles_with_units.get(param, param)
                persian_title = param_map_persian.get(param, param)
                combined_title = f"{english_title} - {persian_title}"
                
                title_img_path = self.create_persian_text_image(combined_title, f"temp_title_{safe_param_name}.png", fontsize=18, figsize=(15, 0.5))
                
                fig, ax = plt.subplots(figsize=(6.5, 3.5), dpi=1000)
                
                if param not in ['Symmetry', 'Cadence']:
                    right_trend = full_trend_df[full_trend_df['Leg'] == 'Right']
                    left_trend = full_trend_df[full_trend_df['Leg'] == 'Left']
                    ax.plot(right_trend['Session'], right_trend[param], marker='o', label='Right', color=colors_plot['Right'], lw=2.5, ms=8)
                    ax.plot(left_trend['Session'], left_trend[param], marker='x', label='Left', color=colors_plot['Left'], lw=2.5, ms=8)
                else:
                    unique_trend = full_trend_df.drop_duplicates(subset=['Session'])
                    ax.plot(unique_trend['Session'], unique_trend[param], marker='D', label='Overall', color=colors_plot['Overall'], lw=2.5, ms=8)
                
                ax.set_xlabel("Session Number", fontsize=10); ax.legend(); ax.grid(True, linestyle='--', alpha=0.6);
                ax.xaxis.set_major_locator(MaxNLocator(integer=True))
                plt.tight_layout()
                
                plot_filename = f"temp_plot_{safe_param_name}.png"
                fig.savefig(plot_filename, bbox_inches='tight'); plt.close(fig)

                if title_img_path:
                    elements.append(Image(title_img_path, width=450, height=40)); plot_files_to_delete.append(title_img_path)
                
                elements.append(Spacer(1, 4))
                elements.append(Image(plot_filename, width=480, height=180)); plot_files_to_delete.append(plot_filename)
                
                if (i + 1) % 3 == 0 and (i + 1) < len(parameters_to_plot):
                    elements.append(PageBreak())
                elif (i + 1) < len(parameters_to_plot):
                    elements.append(Spacer(1, 12))

        doc.build(elements, onFirstPage=draw_header_footer, onLaterPages=draw_header_footer)
        
        print(f"\nSuccessfully generated trend report: '{output_pdf_name}'")
        for file_to_delete in plot_files_to_delete:
            if file_to_delete and os.path.exists(file_to_delete):
                os.remove(file_to_delete)
        self.destroy_node()
        rclpy.shutdown()
        sys.exit(0)


def main(args=None):
    rclpy.init(args=args)
    node = ReportGeneratorNode()
    rclpy.spin(node)
    print("Terminationg gaid analysis")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
