# Small-Sampling Stability When \(CBK_D\) Is Schur

## 1. Question

Consider the continuous-time plant

\[
\dot{x}(t)=Ax(t)+Bu(t),\qquad y(t)=Cx(t),
\tag{1}
\]

and the ideal continuous-time PID law

\[
u(t)=-K_Py(t)-K_Iz(t)-K_D\dot{y}(t),\qquad \dot{z}(t)=y(t).
\tag{2}
\]

The sampled finite-difference implementation replaces \(\dot{y}(t)\) by the backward difference

\[
\frac{y_k-y_{k-1}}{h}.
\tag{3}
\]

The question is whether the sampled lifted system is stable when the continuous-time ideal PID closed loop is stable and

\[
D:=CBK_D
\tag{4}
\]

is Schur, meaning

\[
\rho(D)<1.
\tag{5}
\]

The answer is yes, but only for sufficiently small sampling periods. More precisely, for each fixed PID gain triple \((K_P,K_I,K_D)\) satisfying the conditions below, there exists a number \(h^*>0\) such that the sampled finite-difference PID implementation is exponentially stable for every

\[
0<h<h^*.
\tag{6}
\]

The number \(h^*\) depends on the plant matrices and on the chosen PID gains. It is not generally available as a simple closed-form expression from the spectral splitting theorem alone.

## 2. The exact conditions

Define

\[
E:=I_n+BK_DC,\qquad D:=CBK_D.
\tag{7}
\]

The ideal continuous-time PID closed-loop matrix is

\[
A_{\mathrm{id}}:=
\begin{bmatrix}
E^{-1}(A-BK_PC) & -E^{-1}BK_I\\
C & 0
\end{bmatrix}.
\tag{8}
\]

The required conditions are

\[
A_{\mathrm{id}}\ \text{is Hurwitz},
\tag{9}
\]

and

\[
D=CBK_D\ \text{is Schur}.
\tag{10}
\]

Condition (10) also implies the continuous-time well-posedness condition. Indeed, by Sylvester's determinant identity,

\[
\det(I_n+BK_DC)=\det(I_p+CBK_D)=\det(I_p+D).
\tag{11}
\]

If \(D\) is Schur, then every eigenvalue \(\nu\) of \(D\) satisfies \(|\nu|<1\). Hence \(-1\) is not an eigenvalue of \(D\), so

\[
\det(I_p+D)\neq 0.
\tag{12}
\]

Therefore,

\[
\det(E)\neq 0,
\tag{13}
\]

and the ideal continuous-time PID equation is well posed.

## 3. The sampled lifted matrix

Let

\[
\Phi_h:=e^{Ah},\qquad \Gamma_h:=\int_0^h e^{A\tau}\,d\tau.
\tag{14}
\]

For the lifted state

\[
\chi_k:=
\begin{bmatrix}
x_k\\
z_k\\
r_k
\end{bmatrix},
\qquad r_k:=y_{k-1},
\tag{15}
\]

the exact sampled system has the form

\[
\chi_{k+1}=A_h\chi_k,
\tag{16}
\]

where

\[
A_h=
\begin{bmatrix}
\Phi_h-\Gamma_hBK_PC-h^{-1}\Gamma_hBK_DC & -\Gamma_hBK_I & h^{-1}\Gamma_hBK_D\\
hC & I_p & 0\\
C & 0 & 0
\end{bmatrix}.
\tag{17}
\]

The sampled implementation is exponentially stable if and only if \(A_h\) is Schur, that is,

\[
\rho(A_h)<1.
\tag{18}
\]

## 4. Why Schur \(CBK_D\) gives small-sampling stability

The key spectral splitting result says the eigenvalues of \(A_h\) can be divided into two groups for sufficiently small \(h>0\).

Let

\[
\mu_1,\ldots,\mu_{n+p}
\tag{19}
\]

be the eigenvalues of \(A_{\mathrm{id}}\), counted with algebraic multiplicity, and let

\[
\nu_1,\ldots,\nu_p
\tag{20}
\]

be the eigenvalues of \(D=CBK_D\), counted with algebraic multiplicity. Then the sampled eigenvalues can be labeled so that

\[
\lambda_j(h)=1+h\mu_j+o(h),\qquad j=1,\ldots,n+p,
\tag{21}
\]

and

\[
\lambda_{n+p+\ell}(h)\to -\nu_\ell,
\qquad \ell=1,\ldots,p.
\tag{22}
\]

The first group is the slow group. These eigenvalues are the sampled versions of the continuous-time ideal PID modes. The second group is the fast group. These eigenvalues are created by the finite-difference derivative memory.

If \(A_{\mathrm{id}}\) is Hurwitz, then

\[
\operatorname{Re}\mu_j<0,
\qquad j=1,\ldots,n+p.
\tag{23}
\]

For small \(h\), the leading slow approximation satisfies

\[
|1+h\mu_j|^2=1+2h\operatorname{Re}\mu_j+h^2|\mu_j|^2<1.
\tag{24}
\]

Since the actual slow eigenvalue is

\[
\lambda_j(h)=1+h\mu_j+o(h),
\tag{25}
\]

the same strict inequality remains true for all sufficiently small \(h\). Hence all slow sampled eigenvalues lie inside the open unit disk when \(h\) is small enough.

If \(D\) is Schur, then

\[
|\nu_\ell|<1,
\qquad \ell=1,\ldots,p.
\tag{26}
\]

Because the fast sampled eigenvalues satisfy

\[
\lambda_{n+p+\ell}(h)\to -\nu_\ell,
\tag{27}
\]

they also lie inside the open unit disk for all sufficiently small \(h\). Therefore every eigenvalue of \(A_h\) lies inside the open unit disk for sufficiently small \(h\). Thus \(A_h\) is Schur, and the sampled implementation is exponentially stable.

## 5. Existence of \(h^*\)

Define the continuous-time spectral margin

\[
\alpha:=-\max_{1\le j\le n+p}\operatorname{Re}\mu_j.
\tag{28}
\]

If \(A_{\mathrm{id}}\) is Hurwitz, then

\[
\alpha>0.
\tag{29}
\]

Define the fast-mode Schur margin

\[
m:=1-\rho(D).
\tag{30}
\]

If \(D\) is Schur, then

\[
m>0.
\tag{31}
\]

The two positive margins \(\alpha\) and \(m\) are the reason a positive \(h^*\) exists. The slow eigenvalues start at \(1\), but they move into the unit disk with first-order direction \(\mu_j\), whose real part is strictly negative. The fast eigenvalues converge to \(-\nu_\ell\), and these limits are already strictly inside the unit disk because \(|\nu_\ell|<1\).

A theoretical definition of the largest guaranteed small-sampling interval is

\[
h_{\max}:=\sup\left\{\bar{h}>0:\rho(A_h)<1\ \text{for every}\ h\in(0,\bar{h})\right\}.
\tag{32}
\]

The spectral splitting theorem implies

\[
h_{\max}>0.
\tag{33}
\]

Any number

\[
0<h^*<h_{\max}
\tag{34}
\]

is a valid small-sampling stability threshold.

## 6. A more explicit sufficient bound if perturbation errors are known

The theorem itself gives an existence result, not a closed-form computable formula for \(h^*\). However, the slow-mode part has a simple interpretation. If

\[
\mu_j=a_j+ib_j,
\qquad a_j=\operatorname{Re}\mu_j<0,
\tag{35}
\]

then

\[
\begin{aligned}
|1+h\mu_j|^2
&=(1+ha_j)^2+h^2b_j^2\\
&=1+2ha_j+h^2|\mu_j|^2.
\end{aligned}
\tag{36}
\]

Therefore the unperturbed slow approximation \(1+h\mu_j\) lies inside the open unit disk whenever

\[
0<h<\frac{-2\operatorname{Re}\mu_j}{|\mu_j|^2}.
\tag{37}
\]

Since

\[
-\operatorname{Re}\mu_j\ge \alpha,
\qquad |\mu_j|\le \beta:=\max_{1\le j\le n+p}|\mu_j|,
\tag{38}
\]

a uniform sufficient bound for all unperturbed slow modes is

\[
0<h<\frac{2\alpha}{\beta^2}.
\tag{39}
\]

This is the clean Euler-type bound controlled by the continuous-time stability margin \(\alpha\). The actual sampled eigenvalues, however, contain the \(o(h)\) perturbation in (21), so one still needs a small extra margin.

Let the slow error be

\[
r_s(h):=\max_{1\le j\le n+p}\left|\frac{\lambda_j(h)-1}{h}-\mu_j\right|.
\tag{40}
\]

The spectral splitting result gives

\[
r_s(h)\to 0
\quad \text{as}\quad h\to 0.
\tag{41}
\]

Fix any number

\[
0<\eta<1.
\tag{42}
\]

If \(h\) is small enough so that

\[
r_s(h)\le \eta\alpha,
\tag{43}
\]

then each slow eigenvalue can be written as

\[
\lambda_j(h)=1+hq_j(h),
\qquad q_j(h):=\mu_j+\varepsilon_j(h),
\qquad |\varepsilon_j(h)|\le \eta\alpha.
\tag{44}
\]

Therefore,

\[
\operatorname{Re}q_j(h)\le -(1-\eta)\alpha,
\qquad |q_j(h)|\le \beta+\eta\alpha.
\tag{45}
\]

Then

\[
\begin{aligned}
|\lambda_j(h)|^2
&=|1+hq_j(h)|^2\\
&=1+2h\operatorname{Re}q_j(h)+h^2|q_j(h)|^2\\
&\le 1-2(1-\eta)\alpha h+h^2(\beta+\eta\alpha)^2.
\end{aligned}
\tag{46}
\]

Hence all slow eigenvalues are inside the unit disk whenever (43) holds and

\[
0<h<\frac{2(1-\eta)\alpha}{(\beta+\eta\alpha)^2}.
\tag{47}
\]

For the fast eigenvalues, note that (22) means the limits \(-\nu_\ell\) are independent of \(h\), not that the fast sampled eigenvalues themselves are independent of \(h\). Define

\[
r_f(h):=\max_{1\le \ell\le p}\left|\lambda_{n+p+\ell}(h)+\nu_\ell\right|.
\tag{48}
\]

The spectral splitting result gives

\[
r_f(h)\to 0
\quad \text{as}\quad h\to 0.
\tag{49}
\]

If \(h\) is small enough so that

\[
r_f(h)\le \frac{m}{2},
\tag{50}
\]

then

\[
|\lambda_{n+p+\ell}(h)|\le |\nu_\ell|+\frac{m}{2}\le \rho(D)+\frac{m}{2}=1-\frac{m}{2}<1.
\tag{51}
\]

Thus a sufficient \(h^*\) is any positive number satisfying the three requirements

\[
\begin{aligned}
0<h^*&<\frac{2(1-\eta)\alpha}{(\beta+\eta\alpha)^2},\\
r_s(h)&\le \eta\alpha\quad \text{for every}\quad h\in(0,h^*),\\
r_f(h)&\le \frac{m}{2}\quad \text{for every}\quad h\in(0,h^*).
\end{aligned}
\tag{52}
\]

This formula is mathematically useful because it shows exactly which margins control the allowable sampling period. It also contains the previous bound as the special choice \(\eta=1/4\). A cleaner displayed choice is \(\eta=1/2\), which gives the slow-mode condition

\[
0<h<\frac{\alpha}{\left(\beta+\frac{\alpha}{2}\right)^2},
\qquad r_s(h)\le \frac{\alpha}{2}.
\tag{53}
\]

In practice, however, the functions \(r_s(h)\) and \(r_f(h)\) are not usually known analytically. If computable constants \(C_s>0\) and \(C_f>0\) are available such that

\[
r_s(h)\le C_s h,
\qquad r_f(h)\le C_f h
\tag{54}
\]

for \(0<h\le \bar{h}\), then one conservative choice is

\[
\begin{aligned}
h^*:=\min\left\{
\bar{h},
\frac{\eta\alpha}{C_s},
\frac{m}{2C_f},
\frac{2(1-\eta)\alpha}{(\beta+\eta\alpha)^2}
\right\}.
\end{aligned}
\tag{55}
\]

This is a sufficient bound, not an optimal one. The parameter \(\eta\) trades off the required accuracy of the slow perturbation bound against the size of the Euler-type slow-mode sampling interval.

## 7. Practical selection of \(h\)

For a concrete plant and a concrete PID gain triple, the most direct practical procedure is:

1. Verify that \(A_{\mathrm{id}}\) is Hurwitz.
2. Verify that \(D=CBK_D\) is Schur.
3. For candidate values of \(h\), construct the exact lifted matrix \(A_h\) in (17).
4. Compute \(\rho(A_h)\).
5. Choose \(h\) with a strict numerical margin, for example \(\rho(A_h)\le 1-\delta\) for some desired \(\delta>0\).

For certification at one fixed sampling period, one may also use the discrete-time Lyapunov inequality

\[
A_h^\top P_hA_h-P_h\prec 0,
\qquad P_h=P_h^\top\succ 0.
\tag{56}
\]

This proves that the sampled implementation is stable at that particular value of \(h\). To certify a whole interval \((0,h^*)\), one needs either the asymptotic argument above, a rigorous perturbation bound, or an interval computation over \(h\).

## 8. Important nuance: fixed gains versus a family of gains

For each fixed PID gain triple satisfying

\[
A_{\mathrm{id}}\ \text{is Hurwitz},
\qquad \rho(CBK_D)<1,
\tag{57}
\]

there exists a positive threshold \(h^*\) such that the corresponding sampled implementation is stable for every \(0<h<h^*\).

However, this does not automatically give one common \(h^*\) for all continuous-time stabilizing PID gains. A common \(h^*\) for a family of gains requires uniform margins, for example

\[
\max_{\mu\in\operatorname{spec}(A_{\mathrm{id}})}\operatorname{Re}\mu\le -\alpha_0<0
\tag{58}
\]

and

\[
\rho(CBK_D)\le 1-m_0<1
\tag{59}
\]

throughout that family, together with uniform perturbation control of the sampled eigenvalues. Without such uniform margins, a sequence of stabilizing PID gains may approach the Hurwitz boundary or the Schur boundary, and the associated admissible \(h^*\) may approach zero.

## 9. Final conclusion

If the ideal continuous-time PID closed loop is stable and \(CBK_D\) is Schur, then the sampled finite-difference PID implementation is stable for all sufficiently small sampling periods. Equivalently, there exists \(h^*>0\) such that

\[
0<h<h^*\quad \Longrightarrow \quad \rho(A_h)<1.
\tag{60}
\]

The threshold \(h^*\) is controlled by two independent stability margins:

\[
\alpha=-\max_{\mu\in\operatorname{spec}(A_{\mathrm{id}})}\operatorname{Re}\mu
\tag{61}
\]

and

\[
m=1-\rho(CBK_D).
\tag{62}
\]

The larger these margins are, the more room there is to choose a non-small sampling period. If either margin is close to zero, the guaranteed \(h^*\) can be very small.
