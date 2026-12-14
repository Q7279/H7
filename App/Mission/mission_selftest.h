/**
 * @file mission_selftest.h
 * @brief 鏁村満鐘舵€佹満绂荤嚎鑷锛堥粯璁ゅ叧闂紱鍙渶 USART1锛屼笉闇€瑕佺數鏈?瑙嗚/鎸夐敭锛? */
#ifndef MISSION_SELFTEST_H
#define MISSION_SELFTEST_H

/** 1=App_Init 璺戞暣鍦虹姸鎬佹満鑷锛堝浐瀹氳緭鍏ワ級锛涚敓浜т繚鎸?0 */
#ifndef MISSION_SELFTEST
#define MISSION_SELFTEST 0
#endif

/** 鐢ㄥ浐瀹氳緭鍏ヨ窇 IDLE鈫掆€︹啋DONE锛屾墦鍗扮姸鎬佽縼绉讳笌 PASS/FAIL */
void Mission_Selftest_Run(void);

#endif /* MISSION_SELFTEST_H */
