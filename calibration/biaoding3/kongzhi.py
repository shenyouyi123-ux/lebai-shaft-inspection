#!/usr/bin/env python3
# coding=utf-8
import os
import time
import sys
from datetime import datetime
from pymycobot.mycobot import MyCobot
from pymycobot.genre import Angle
from pymycobot.genre import Coord

# 尝试导入 openpyxl，如果未安装则提示安装
try:
    from openpyxl import Workbook, load_workbook
    HAS_EXCEL = True
except ImportError:
    HAS_EXCEL = False
    print("警告: 未安装 openpyxl 库，无法保存到 Excel 文件")
    print("请运行: pip install openpyxl")

class MyCobotController:
    def __init__(self, port='/dev/ttyUSB0', baudrate=1000000):
        """初始化机械臂控制器"""
        self.mc = MyCobot(port, baudrate)
        self.speed = 50
        self.excel_file = "position.xlsx"
        print(f"机械臂控制器初始化成功 (端口: {port}, 波特率: {baudrate})")
        print("当前状态: {}".format("已使能" if self._check_power_status() else "未使能"))
        
        # 初始化Excel文件
        if HAS_EXCEL:
            self._init_excel_file()
        
    def _check_power_status(self):
        """检查机械臂使能状态"""
        try:
            # 尝试获取坐标，如果能获取则说明已使能
            coords = self.mc.get_coords()
            return coords is not None
        except:
            return False
    
    def _init_excel_file(self):
        """初始化Excel文件，如果文件不存在则创建"""
        try:
            if not os.path.exists(self.excel_file):
                # 创建新的工作簿
                wb = Workbook()
                ws = wb.active
                ws.title = "Position Data"
                
                # 设置表头（只包含坐标数据）
                headers = ["X", "Y", "Z", "Rx", "Ry", "Rz"]
                ws.append(headers)
                
                # 设置列宽
                ws.column_dimensions['A'].width = 12  # X
                ws.column_dimensions['B'].width = 12  # Y
                ws.column_dimensions['C'].width = 12  # Z
                ws.column_dimensions['D'].width = 12  # Rx
                ws.column_dimensions['E'].width = 12  # Ry
                ws.column_dimensions['F'].width = 12  # Rz
                
                # 保存文件
                wb.save(self.excel_file)
                print(f"✓ 已创建Excel文件: {self.excel_file}")
            else:
                print(f"✓ 使用现有Excel文件: {self.excel_file}")
                
        except Exception as e:
            print(f"✗ 初始化Excel文件失败: {str(e)}")
    
    def _save_to_excel(self, coords):
        """将坐标数据保存到Excel文件"""
        if not HAS_EXCEL:
            print("✗ 无法保存: openpyxl 库未安装")
            return False
            
        try:
            # 加载现有工作簿
            wb = load_workbook(self.excel_file)
            ws = wb.active
            
            # 获取当前行数（从第二行开始）
            next_row = ws.max_row + 1
            
            # 只保存坐标数据，不保存序号和时间戳
            ws.append([
                round(coords[0], 2),  # X
                round(coords[1], 2),  # Y
                round(coords[2], 2),  # Z
                round(coords[3], 2),  # Rx
                round(coords[4], 2),  # Ry
                round(coords[5], 2)   # Rz
            ])
            
            # 保存文件
            wb.save(self.excel_file)
            
            # 读取文件查看总记录数
            wb2 = load_workbook(self.excel_file)
            ws2 = wb2.active
            total_records = ws2.max_row - 1  # 减去表头行
            
            print(f"✓ 数据已保存到 {self.excel_file} (第{next_row}行)")
            print(f"✓ 当前共保存 {total_records} 条记录")
            
            # 显示刚保存的数据
            print("✓ 保存的数据:")
            print(f"   X: {coords[0]:.2f}, Y: {coords[1]:.2f}, Z: {coords[2]:.2f}")
            print(f"   Rx: {coords[3]:.2f}, Ry: {coords[4]:.2f}, Rz: {coords[5]:.2f}")
            
            return True
            
        except Exception as e:
            print(f"✗ 保存到Excel失败: {str(e)}")
            return False
    
    def power_on(self):
        """使能机械臂（锁定位置，不能手动移动）"""
        print("\n正在使能机械臂...")
        self.mc.power_on()
        time.sleep(1)  # 等待机械臂响应
        if self._check_power_status():
            print("✓ 机械臂已使能（不能手动移动）")
        else:
            print("✗ 使能失败")
    
    def power_off(self):
        """卸载机械臂（可以手动移动）"""
        print("\n正在卸载机械臂...")
        self.mc.power_off()
        time.sleep(1)  # 等待机械臂响应
        if not self._check_power_status():
            print("✓ 机械臂已卸载（可以手动移动）")
        else:
            print("✗ 卸载失败")
    
    def read_coords(self):
        """读取末端坐标并保存到Excel"""
        print("\n正在读取末端坐标...")
        try:
            coords = self.mc.get_coords()
            if coords:
                print("末端坐标:")
                print("  X: {:.2f} mm".format(coords[0]))
                print("  Y: {:.2f} mm".format(coords[1]))
                print("  Z: {:.2f} mm".format(coords[2]))
                print("  Rx: {:.2f} °".format(coords[3]))
                print("  Ry: {:.2f} °".format(coords[4]))
                print("  Rz: {:.2f} °".format(coords[5]))
                
                # 保存到Excel文件
                if HAS_EXCEL:
                    success = self._save_to_excel(coords)
                    if not success:
                        print("✗ 数据保存失败")
                else:
                    print("✗ 无法保存到Excel，openpyxl库未安装")
                
                return coords
            else:
                print("✗ 无法获取坐标（机械臂可能未使能）")
                return None
        except Exception as e:
            print("✗ 读取坐标时出错: {}".format(str(e)))
            return None
    
    def display_menu(self):
        """显示控制菜单"""
        os.system('clear' if os.name == 'posix' else 'cls')
        print("=" * 50)
        print("      MyCobot 机械臂控制程序")
        print("=" * 50)
        print("\n控制指令:")
        print("  [N] 使能机械臂 (Power ON) - 锁定位置")
        print("  [F] 卸载机械臂 (Power OFF) - 可手动移动")
        print("  [R] 读取末端坐标并保存到Excel")
        print("  [Q] 退出程序")
        print("  [H] 显示帮助菜单")
        print("\n当前状态: {}".format("已使能" if self._check_power_status() else "未使能"))
        if HAS_EXCEL and os.path.exists(self.excel_file):
            try:
                wb = load_workbook(self.excel_file)
                ws = wb.active
                total_records = ws.max_row - 1
                print(f"Excel文件: {self.excel_file} ({total_records} 条坐标记录)")
                if total_records > 0:
                    # 显示最后一条记录
                    last_row = ws.max_row
                    last_data = []
                    for col in range(1, 7):  # 6列数据
                        cell = ws.cell(row=last_row, column=col)
                        last_data.append(cell.value)
                    print(f"最后记录: X:{last_data[0]}, Y:{last_data[1]}, Z:{last_data[2]}")
            except:
                print(f"Excel文件: {self.excel_file}")
        print("=" * 50)
    
    def run(self):
        """运行主控制循环"""
        self.display_menu()
        
        while True:
            try:
                # 等待用户输入
                print("\n请输入指令 (N/F/R/H/Q): ", end="")
                sys.stdout.flush()  # 确保提示立即显示
                key = input().strip().upper()
                
                if key == 'N':
                    self.power_on()
                    self.display_menu()
                    
                elif key == 'F':
                    self.power_off()
                    self.display_menu()
                    
                elif key == 'R':
                    self.read_coords()
                    print("\n按任意键返回菜单...", end="")
                    input()  # 等待用户按任意键
                    self.display_menu()
                    
                elif key == 'H':
                    self.display_menu()
                    
                elif key == 'Q':
                    print("\n正在退出程序...")
                    time.sleep(0.5)
                    break
                    
                else:
                    print("\n无效指令，请输入 N, F, R, H 或 Q")
                    
            except KeyboardInterrupt:
                print("\n\n检测到中断信号，正在退出...")
                break
            except Exception as e:
                print("\n程序运行出错: {}".format(str(e)))
                print("按任意键继续...", end="")
                input()
                self.display_menu()
        
        print("程序已退出")

def main():
    """主函数"""
    print("正在初始化机械臂连接...")
    
    try:
        # 创建控制器实例
        controller = MyCobotController('/dev/ttyUSB0', 1000000)
        
        # 运行控制程序
        controller.run()
        
    except Exception as e:
        print("初始化失败: {}".format(str(e)))
        print("请检查:")
        print("  1. 机械臂是否正确连接")
        print("  2. 串口权限是否正确 (sudo chmod 666 /dev/ttyUSB0)")
        print("  3. 是否有其他程序正在使用机械臂")
        
        # 提示用户是否重试
        retry = input("\n是否重试? (y/n): ").strip().lower()
        if retry == 'y':
            main()
        else:
            print("程序退出")

if __name__ == "__main__":
    main()