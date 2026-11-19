#include <casadi/core/dm_fwd.hpp>
#include <casadi/core/function.hpp>
#include <casadi/core/generic_matrix.hpp>
#include <casadi/core/slice.hpp>
#include <iostream>
#include <casadi/casadi.hpp>
#include <casadi/core/sx.hpp>
#include <Eigen/Dense>
#include <vector>



#define M_PI 3.14159265358979323846
#define    M_DEG      M_PI/180


using namespace casadi;
using namespace std;
using namespace Eigen;




vector<double> q_state = {0, 0, 0};
vector<double> dq_state = {0, 0, 0};
vector<double> ddq_state = {0, 0, 0};

Vector3d gravity_vector = {0, 0, -9.81};

// DH参数: {d, a, alpha}

vector<Vector3d> DH_params = {
    {0.25, 0,    M_PI/2},
    {0,    0.35, 0},
    {0,    0.25, 0}
};

vector<double> link_mass = {2.0, 1.6, 1.0};

// 局部坐标下的质心位置 (Vector3d)
vector<Vector3d> link_com = {
    {0,      -0.125, 0},
    {-0.175, 0,      0},
    {-0.125, 0,      0}
};

// 转动惯量 (直接使用 Matrix3d，且只填对角线即可)
vector<Matrix3d> link_inertia = {
    // 连杆 1
    (Matrix3d() << 0.015,  0,      0,
                   0,      0.008,  0,
                   0,      0,      0.015).finished(),
                   
    // 连杆 2
    (Matrix3d() << 0.0025, 0,      0,
                   0,      0.0175, 0,
                   0,      0,      0.0175).finished(),
                   
    // 连杆 3
    (Matrix3d() << 0.0015, 0,      0,
                   0,      0.006,  0,
                   0,      0,      0.006).finished()
};



//标准DH变换矩阵
SX DH_T(const SX& theta,  double d, double a, double alpha) {
   
    const SX c = cos(theta);
    const SX s = sin(theta);
    const SX ca = cos(alpha);
    const SX sa = sin(alpha);

    return SX::vertcat({SX::horzcat({c, -s*ca, s*sa, a*c}),
                    SX::horzcat({s, c*ca, -c*sa, a*s}),
                    SX::horzcat({0, sa, ca, d}),
                    SX::horzcat({0, 0, 0, 1})});
}

// 转换为 CasADi SX
auto toSX = [](const Vector3d& v) {
    return SX::vertcat({v(0), v(1), v(2)});
};







int main() {

   system("chcp 65001 > nul");   // 切换控制台到 UTF-8

    SX q = SX::sym("q", 3);
    SX dq = SX::sym("dq", 3);
    SX ddq = SX::sym("ddq", 3);


    
    q_state =  {M_DEG * 20, M_DEG * -35, M_DEG * 50}; // 设置关节角度
    dq_state = {0.3, -0.2, 0.15}; // 设置关节速度
    ddq_state = {0.4, 0.1, -0.3}; // 设置关节加速度

    SX T01 = DH_T(q(0), DH_params[0][0], DH_params[0][1], DH_params[0][2]);
    SX T12 = DH_T(q(1), DH_params[1][0], DH_params[1][1], DH_params[1][2]);
    SX T23 = DH_T(q(2), DH_params[2][0], DH_params[2][1], DH_params[2][2]);
    SX T02 = SX::mtimes(T01, T12);
    SX T03 = SX::mtimes(T02, T23);

    SX jw = SX::horzcat(
        {
            SX::vertcat({0, 0, 1}), 
            T01(Slice(0,3),2),
            T02(Slice(0,3), 2)
        }); // 关节轴向量

    SX Jv03 = jacobian(T03(Slice(0,3),3), q); // 提取末端位置并计算雅可比矩阵
    SX Jv02 = jacobian(T02(Slice(0,3),3), q); // 提取2号关节位置并计算雅可比矩阵
    SX Jv01 = jacobian(T01(Slice(0,3),3), q); // 提取1号关节位置并计算雅可比矩阵

    SX E_Speed = SX::mtimes(Jv03, dq); // 末端速度
    SX Speed_02 = SX::mtimes(Jv02, dq); // 2号关节速度
    SX Speed_01 = SX::mtimes(Jv01, dq); // 1号关节速度



    SX E_w = SX::mtimes(jw, dq); // 末端角速度

    //SX E_Acc = SX::mtimes(Jv, ddq) + SX::mtimes(jacobian(SX::mtimes(Jv, dq),q),dq); // 末端加速度
    SX E_Acc = SX::mtimes(Jv03, ddq) + SX::mtimes(jtimes(Jv03,q,dq), dq); // 末端加速度，使用jtimes函数
    SX E_w_Acc = SX::mtimes(jw, ddq) + SX::mtimes(jtimes(jw,q,dq), dq); // 末端角加速度




    // 质心在基坐标系下的位置（保留 q 的符号依赖）
    SX position_c1 = SX::mtimes(T01(Slice(0,3), Slice(0,3)), toSX(link_com[0]))
        + T01(Slice(0,3), 3);

    SX position_c2 = SX::mtimes(T02(Slice(0,3), Slice(0,3)), toSX(link_com[1]))
        + T02(Slice(0,3), 3);

    SX position_c3 = SX::mtimes(T03(Slice(0,3), Slice(0,3)), toSX(link_com[2]))
        + T03(Slice(0,3), 3);


    SX position_c = SX::horzcat({position_c1,position_c2,position_c3}); // 质心位置矩阵

    Function f_position_c = Function("f_position_c", {q}, {position_c}); // 质心位置函数 
    auto position_c_eval = f_position_c(DM{q_state}); // 计算质心位置
    cout << "质心位置:\n" << position_c_eval[0].T() << endl;








    Function f_T03 = Function("f_T03", {q}, {T03});
    Function f_T02 = Function("f_T02", {q}, {T02});
    Function f_T01 = Function("f_T01", {q}, {T01});

    Function f_positionE = Function("f_positionE", {q}, {Jv03});



    Function f_speed = Function("f_speed", {q, dq}, {E_Speed});
    Function f_speed_02 = Function("f_speed_02", {q, dq}, {Speed_02});
    Function f_speed_01 = Function("f_speed_01", {q, dq}, {Speed_01});

    Function f_Jaco_v = Function("f_Jaco", {q}, {Jv03});
    Function f_Jaco_w = Function("f_Jaco_w", {q}, {jw});
    Function f_Acc = Function("f_Acc", {q, dq, ddq}, {E_Acc});
    Function f_we = Function("f_we", {q,dq}, {E_w}); // 重力向量函数
    Function f_we_Acc = Function("f_we_Acc", {q, dq, ddq}, {E_w_Acc}); // 重力向量函数


    










    vector<DM> FK = f_T03(DM{q_state});
    vector<DM> FK_02 = f_T02(DM{q_state});
    vector<DM> FK_01 = f_T01(DM{q_state});
    vector<DM> J_eval_v = f_Jaco_v(DM{q_state});
    vector<DM> speed = f_speed(vector<DM>{DM{q_state}, DM{dq_state}});
    vector<DM> J_eval_w = f_Jaco_w(DM{q_state});
    vector<DM> Acc_eval = f_Acc(vector<DM>{DM{q_state}, DM{dq_state}, DM{ddq_state}});
    vector<DM> we_eval = f_we(vector<DM>{DM{q_state}, DM{dq_state}});
    vector<DM> we_Acc_eval = f_we_Acc(vector<DM>{DM{q_state}, DM{dq_state}, DM{ddq_state}});




    cout << "平移旋转变换矩阵 T03:\n" << FK[0] << endl;
    cout << "平移旋转变换矩阵 T02:\n" << FK_02[0] << endl;
    cout << "平移旋转变换矩阵 T01:\n" << FK_01[0] << endl;
    cout << "线速度雅可比 Jv\n" << J_eval_v[0] << endl;
    cout << "旋转轴 角速度雅可比 Jw:\n" << J_eval_w[0] << endl;
    cout<<"关节旋转轴所在原点\n"<<"[0, 0, 0]\n"<<FK_01[0](Slice(0,3),3)<<"\n"<<FK_02[0](Slice(0,3),3)<<"\n"<<endl;

    cout << "末端执行器速度:\n" << speed[0] << endl;
    cout << "末端执行器加速度:\n" << Acc_eval[0] << endl;

    cout << "末端执行器角速度:\n" << we_eval[0] << endl;
    cout << "末端执行器角加速度:\n" << we_Acc_eval[0] << endl;


    // 相邻坐标系原点之间的位移（基坐标系）
    SX r01 = T01(Slice(0,3),3);
    SX r12 = T02(Slice(0,3),3) - T01(Slice(0,3),3);
    SX r23 = T03(Slice(0,3),3) - T02(Slice(0,3),3);


    // 计算每个连杆的角速度
    vector<SX> we_links(3);
    we_links[0] = 0 +   jw(Slice(0,3),0) * dq(0);
    we_links[1] = we_links[0] + jw(Slice(0,3),1) * dq(1);
    we_links[2] = we_links[1] + jw(Slice(0,3),2) * dq(2);
    Function f_we_links = Function("f_we_links", {q, dq}, {we_links[0], we_links[1], we_links[2]});
    vector<DM> we_links_eval = f_we_links(vector<DM>{DM{q_state}, DM{dq_state}});
    for(int i = 0; i < 3; i++) {
       cout << "Link " << i+1 << " angular velocity:\n" << we_links_eval[i] << endl;
    }

    // 计算每个连杆的角加速度
    vector<SX> we_links_acc(3);
    we_links_acc[0] = 0  + jw(Slice(),0) * ddq(0)+ cross(we_links[0], jw(Slice(),0)) * dq(0);
    we_links_acc[1] = we_links_acc[0]  + jw(Slice(),1) * ddq(1)+ cross(we_links[0], jw(Slice(),1)) * dq(1);
    we_links_acc[2] = we_links_acc[1]  + jw(Slice(),2) * ddq(2)+ cross(we_links[1], jw(Slice(),2)) * dq(2);
    Function f_we_links_acc = Function("f_we_links_acc", {q, dq, ddq}, {we_links_acc[0], we_links_acc[1], we_links_acc[2]});
    vector<DM> we_links_acc_eval = f_we_links_acc(vector<DM>{DM{q_state}, DM{dq_state}, DM{ddq_state}});
    for(int i = 0; i < 3; i++) {
       cout << "Link " << i+1 << " angular acceleration:\n" << we_links_acc_eval[i] << endl;
    }

    // 计算每个连杆的线速度
    vector<SX> v_links(3);
    v_links[0] =  0 + cross(we_links[0], T01(Slice(0,3),3)) ;
    v_links[1] =  v_links[0] +cross(we_links[1], T02(Slice(0,3),3)-T01(Slice(0,3),3)) ;
    v_links[2] =  v_links[1] + cross(we_links[2], T03(Slice(0,3),3)-T02(Slice(0,3),3)) ;
    Function f_v_links = Function("f_v_links", {q, dq}, {v_links[0], v_links[1], v_links[2]});
    vector<DM> v_links_eval = f_v_links(vector<DM>{DM{q_state}, DM{dq_state}});
    for(int i = 0; i < 3; i++) {
       cout << "Link " << i+1 << " linear velocity:\n" << v_links_eval[i] << endl;
    }

    // 计算每个连杆的线加速度
    vector<SX> a_links(3);
    a_links[0] =  0     +      cross(we_links_acc[0],T01(Slice(0,3),3)) 
                + cross(we_links[0], cross(we_links[0], T01(Slice(0,3),3))) ;
    a_links[1] =  a_links[0] + cross(we_links_acc[1],T02(Slice(0,3),3)-T01(Slice(0,3),3))
                + cross(we_links[1], cross(we_links[1], T02(Slice(0,3),3)-T01(Slice(0,3),3))) ;
    a_links[2] =  a_links[1] + cross(we_links_acc[2],T03(Slice(0,3),3)-T02(Slice(0,3),3)) 
                + cross(we_links[2], cross(we_links[2], T03(Slice(0,3),3)-T02(Slice(0,3),3))) ;
    Function f_a_links = Function("f_a_links", {q, dq, ddq}, {a_links[0], a_links[1], a_links[2]});
    vector<DM> a_links_eval = f_a_links(vector<DM>{DM{q_state}, DM{dq_state}, DM{ddq_state}});
    for(int i = 0; i < 3; i++) {
       cout << "Link " << i+1 << " linear acceleration:\n" << a_links_eval[i] << endl;
    }



    //计算每个连杆质心的线速度和线加速度
    vector<SX> v_com_links(3);
    vector<SX> a_com_links(3);
    for(int i = 0; i < 3; i++) {
        SX T_i = (i == 0) ? T01 : ((i == 1) ? T02 : T03);
        // 质心相对连杆原点的位移，转换到基坐标系
        SX r_com = SX::mtimes(T_i(Slice(0,3), Slice(0,3)), toSX(link_com[i]));

        v_com_links[i] = v_links[i] + cross(we_links[i], r_com);
        a_com_links[i] = a_links[i] + cross(we_links_acc[i], r_com) + cross(we_links[i], cross(we_links[i], r_com));
    }   
    Function f_v_com_links = Function("f_v_com_links", {q, dq}, {v_com_links[0], v_com_links[1], v_com_links[2]});
    Function f_a_com_links = Function("f_a_com_links", {q, dq, ddq}, {a_com_links[0], a_com_links[1], a_com_links[2]});
    vector<DM> v_com_links_eval = f_v_com_links(vector<DM>{DM{q_state}, DM{dq_state}});
    vector<DM> a_com_links_eval = f_a_com_links(vector<DM>{DM{q_state}, DM{dq_state}, DM{ddq_state}});
    cout << "\n连杆质心线速度和线加速度:\n";
    for(int i = 0; i < 3; i++) {
       cout << "Link " << i+1 << " center of mass linear velocity:\n" << v_com_links_eval[i] << endl;
       cout << "Link " << i+1 << " center of mass linear acceleration:\n" << a_com_links_eval[i] << endl;
    }




    


    return 0;
}
